/* SPDX-License-Identifier: GPL-3.0-or-later */
/* AV1 slice data/parameter pairing, tile geometry validation and the
 * EndPicture submission policy, against an in-memory V4L2 device. */
#define _GNU_SOURCE
#include <assert.h>
#include <errno.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <linux/media.h>
#define v4l2r_codec_av1 v4l2r_test_codec_av1
#include "../src/codec_av1.c"

/* --- in-memory device: captures controls, completes queues in order --- */

struct submission {
    unsigned int count;
    struct { uint32_t id; uint32_t size; void *data; } ctrl[8];
};

#define MAX_SUBMISSIONS 16
static struct submission log_[MAX_SUBMISSIONS];
static unsigned int log_count;
static unsigned int requests_queued;
static unsigned int fifo_out[64], fifo_out_head, fifo_out_tail;
static unsigned int fifo_cap[64], fifo_cap_head, fifo_cap_tail;

int __wrap_ioctl(int fd, unsigned long request, ...)
{
    (void)fd;
    va_list ap;
    va_start(ap, request);
    void *arg = va_arg(ap, void *);
    va_end(ap);

    if (request == VIDIOC_S_EXT_CTRLS) {
        const struct v4l2_ext_controls *ext = arg;
        struct submission *s;

        assert(log_count < MAX_SUBMISSIONS && ext->count <= 8);
        s = &log_[log_count++];
        s->count = ext->count;
        for (unsigned int i = 0; i < ext->count; i++) {
            s->ctrl[i].id = ext->controls[i].id;
            s->ctrl[i].size = ext->controls[i].size;
            s->ctrl[i].data = malloc(ext->controls[i].size + 1);
            assert(s->ctrl[i].data);
            memcpy(s->ctrl[i].data, ext->controls[i].ptr, ext->controls[i].size);
        }
        return 0;
    }
    if (request == MEDIA_REQUEST_IOC_REINIT)
        return 0;
    if (request == MEDIA_REQUEST_IOC_QUEUE) {
        requests_queued++;
        return 0;
    }
    if (request == VIDIOC_QBUF) {
        const struct v4l2_buffer *b = arg;
        if (V4L2_TYPE_IS_OUTPUT(b->type))
            fifo_out[fifo_out_tail++ % 64] = b->index;
        else
            fifo_cap[fifo_cap_tail++ % 64] = b->index;
        return 0;
    }
    if (request == VIDIOC_DQBUF) {
        struct v4l2_buffer *b = arg;
        if (V4L2_TYPE_IS_OUTPUT(b->type)) {
            if (fifo_out_head == fifo_out_tail) { errno = EAGAIN; return -1; }
            b->index = fifo_out[fifo_out_head++ % 64];
        } else {
            if (fifo_cap_head == fifo_cap_tail) { errno = EAGAIN; return -1; }
            b->index = fifo_cap[fifo_cap_head++ % 64];
        }
        b->flags = 0;
        return 0;
    }
    if (request == VIDIOC_STREAMOFF)
        return 0;
    fprintf(stderr, "unexpected ioctl %#lx\n", request);
    abort();
}

int __wrap_poll(struct pollfd *fds, nfds_t count, int timeout)
{
    (void)timeout;
    for (nfds_t i = 0; i < count; i++)
        fds[i].revents = fds[i].events;
    return (int)count;
}

int __wrap___poll_chk(struct pollfd *fds, nfds_t count, int timeout, size_t size)
{
    assert(count <= size / sizeof(*fds));
    return __wrap_poll(fds, count, timeout);
}

/* --- a registered, streaming AV1 context with four bound surfaces --- */

#define NB_SURFACES 4
static struct v4l2r_driver drv;
static struct VADriverContext va;
static struct v4l2r_context *ctx;
static struct av1_context codec;
static VASurfaceID sid[NB_SURFACES];
static unsigned char output_mem[V4L2R_OUTPUT_BUFFERS][8192];

static void setup(bool submit_at_end)
{
    VAContextID cid;

    assert(!pthread_mutex_init(&drv.mutex, NULL));
    assert(!pthread_mutex_init(&drv.api_mutex, NULL));
    assert(!v4l2r_handles_init(&drv.configs, V4L2R_ID_OFFSET_CONFIG));
    assert(!v4l2r_handles_init(&drv.surfaces, V4L2R_ID_OFFSET_SURFACE));
    assert(!v4l2r_handles_init(&drv.images, V4L2R_ID_OFFSET_IMAGE));
    assert(!v4l2r_handles_init(&drv.buffers, V4L2R_ID_OFFSET_BUFFER));
    assert(!v4l2r_handles_init(&drv.contexts, V4L2R_ID_OFFSET_CONTEXT));
    va.pDriverData = &drv;
    assert(v4l2r_CreateSurfaces2(&va, VA_RT_FORMAT_YUV420, 64, 64, sid,
                                 NB_SURFACES, NULL, 0) == VA_STATUS_SUCCESS);

    cid = v4l2r_handles_alloc(&drv.contexts, sizeof(*ctx));
    ctx = V4L2R_CONTEXT(&drv, cid);
    assert(ctx && !pthread_mutex_init(&ctx->mutex, NULL));
    ctx->drv = &drv;
    ctx->id = cid;
    ctx->diag_serial = v4l2r_diag_context_serial();
    ctx->profile = VAProfileAV1Profile0;
    ctx->codec = &v4l2r_test_codec_av1;
    ctx->codec_priv = &codec;
    ctx->bit_depth = 8;
    ctx->is_avd = true;
    ctx->av1_submit_at_end = submit_at_end;
    ctx->video_fd = 100;
    ctx->media_fd = -1;
    ctx->streaming = true;
    ctx->nb_captures = NB_SURFACES;
    ctx->capture_memory = V4L2_MEMORY_MMAP;
    ctx->capture_format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    ctx->capture_format.fmt.pix_mp = (struct v4l2_pix_format_mplane) {
        .width = 64, .height = 64, .pixelformat = V4L2_PIX_FMT_NV12,
        .num_planes = 1, .plane_fmt = {{ .bytesperline = 64, .sizeimage = 64 * 96 }},
    };
    ctx->output_format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    for (unsigned int i = 0; i < V4L2R_OUTPUT_BUFFERS; i++) {
        ctx->output[i].index = i;
        ctx->output[i].request_fd = 200 + (int)i;
        ctx->output[i].addr = output_mem[i];
        ctx->output[i].size = sizeof(output_mem[i]);
    }
    for (unsigned int i = 0; i < NB_SURFACES; i++) {
        struct v4l2r_surface *surface = V4L2R_SURFACE(&drv, sid[i]);

        ctx->captures[i].surface = surface;
        ctx->captures[i].nb_planes = 1;
        ctx->captures[i].plane_size[0] = 64 * 96;
        for (unsigned int p = 0; p < VIDEO_MAX_PLANES; p++)
            ctx->captures[i].dmabuf_fd[p] = -1;
        surface->ctx = ctx;
        surface->capture_index = (int)i;
    }
}

static void teardown(void)
{
    av1_uninit(ctx);
    v4l2r_handles_destroy(&drv.contexts);
    v4l2r_handles_destroy(&drv.buffers);
    v4l2r_handles_destroy(&drv.images);
    v4l2r_handles_destroy(&drv.surfaces);
    v4l2r_handles_destroy(&drv.configs);
    for (unsigned int i = 0; i < log_count; i++)
        for (unsigned int c = 0; c < log_[i].count; c++)
            free(log_[i].ctrl[c].data);
}

/* --- picture assembly steps --- */

static VADecPictureParameterBufferAV1 pic;
static unsigned char data_a[16] = { '0', '1', '2', '3', '4', '5', '6', '7',
                                    '8', '9', 'a', 'b', 'c', 'd', 'e', 'f' };
static unsigned char data_b[16] = { 'g', 'h', 'i', 'j', 'k', 'l', 'm', 'n',
                                    'o', 'p', 'q', 'r', 's', 't', 'u', 'v' };

static void picture(unsigned int target, unsigned int width, unsigned int height)
{
    memset(&pic, 0, sizeof(pic));
    pic.current_frame = sid[target];
    pic.frame_width_minus1 = width - 1;
    pic.frame_height_minus1 = height - 1;
    pic.tile_cols = pic.tile_rows = 1;
    pic.primary_ref_frame = 7;
    pic.pic_info_fields.bits.show_frame = 1;
    pic.pic_info_fields.bits.uniform_tile_spacing_flag = 1;
    pic.seq_info_fields.fields.subsampling_x = 1;
    pic.seq_info_fields.fields.subsampling_y = 1;
    for (unsigned int i = 0; i < 8; i++)
        pic.ref_frame_map[i] = VA_INVALID_SURFACE;
}

static void begin(void)
{
    struct v4l2r_surface *target = V4L2R_SURFACE_GET(&drv, pic.current_frame);

    assert(v4l2r_picture_begin(ctx, target) == VA_STATUS_SUCCESS);
    ctx->in_picture = true;
    assert(av1_begin_picture(ctx) == VA_STATUS_SUCCESS);
}

static VAStatus render_pic(void)
{
    struct v4l2r_buffer buf = { .type = VAPictureParameterBufferType,
        .data = &pic, .nb_elements = 1, .element_size = sizeof(pic) };
    return av1_render_buffer(ctx, &buf);
}

static VAStatus render_data(unsigned char *data)
{
    struct v4l2r_buffer buf = { .type = VASliceDataBufferType,
        .data = data, .nb_elements = 1, .element_size = 16 };
    return av1_render_buffer(ctx, &buf);
}

/* One parameter buffer holding count (offset, size) pairs; tile column i. */
static VAStatus render_params(unsigned int count, const uint32_t *pairs)
{
    VASliceParameterBufferAV1 slices[8];
    struct v4l2r_buffer buf = { .type = VASliceParameterBufferType,
        .data = slices, .nb_elements = count, .element_size = sizeof(slices[0]) };
    static uint16_t next_col;

    assert(count <= 8);
    if (!codec.nb_va_slices)
        next_col = 0;
    memset(slices, 0, sizeof(slices));
    for (unsigned int i = 0; i < count; i++) {
        slices[i].slice_data_offset = pairs[2 * i];
        slices[i].slice_data_size = pairs[2 * i + 1];
        slices[i].tile_column = next_col++;
    }
    return av1_render_buffer(ctx, &buf);
}

#define PARAMS(...) render_params(sizeof((uint32_t[]){ __VA_ARGS__ }) / \
                                  (2 * sizeof(uint32_t)), (uint32_t[]){ __VA_ARGS__ })

static void finish(void)
{
    ctx->in_picture = false;
    ctx->pic = (struct v4l2r_picture){0};
}

/* The submitted tile entries must be exactly these (offset, size) pairs, and
 * the OUTPUT buffer must hold the data buffers back to back. */
static void expect_tiles(unsigned int n, unsigned int count, const uint32_t *pairs,
                         const char *bytes, size_t nb_bytes)
{
    const struct v4l2_ctrl_av1_tile_group_entry *tiles = NULL;
    unsigned int nb_tiles = 0;

    assert(n < log_count);
    for (unsigned int i = 0; i < log_[n].count; i++)
        if (log_[n].ctrl[i].id == V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY) {
            tiles = log_[n].ctrl[i].data;
            nb_tiles = log_[n].ctrl[i].size / sizeof(*tiles);
        }
    assert(tiles && nb_tiles == count);
    for (unsigned int i = 0; i < count; i++) {
        assert(tiles[i].tile_offset == pairs[2 * i]);
        assert(tiles[i].tile_size == pairs[2 * i + 1]);
        assert(tiles[i].tile_col == i && tiles[i].tile_row == 0);
    }
    assert(!memcmp(output_mem[fifo_out[n]], bytes, nb_bytes));
}

#define EXPECT_TILES(n, bytes, ...) expect_tiles(n, \
    sizeof((uint32_t[]){ __VA_ARGS__ }) / (2 * sizeof(uint32_t)), \
    (uint32_t[]){ __VA_ARGS__ }, bytes, sizeof(bytes) - 1)

/* --- slice data / parameter order --- */

/* Tile columns each successful order case submits; its picture declares a
 * matching uniform layout of that many 64x64 superblock columns. */
static unsigned int order_tiles(const char *name)
{
    if (!strcmp(name, "order-params-first"))
        return 2;
    if (!strncmp(name, "order-", 6))
        return 3;
    return 1;
}

static void order_case(const char *name)
{
    unsigned int tiles = order_tiles(name);

    picture(0, 64 * tiles, 64);
    pic.tile_cols = tiles;
    begin();
    assert(render_pic() == VA_STATUS_SUCCESS);

    if (!strcmp(name, "order-params-first")) {
        /* FFmpeg: all parameters, then the data they describe. */
        assert(PARAMS(0, 6, 6, 10) == VA_STATUS_SUCCESS);
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(av1_end_picture(ctx) == VA_STATUS_SUCCESS);
        EXPECT_TILES(0, "0123456789abcdef", 0, 6, 6, 10);
    } else if (!strcmp(name, "order-params-first-repeat")) {
        assert(PARAMS(2, 14) == VA_STATUS_SUCCESS);
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(0, 4, 4, 12) == VA_STATUS_SUCCESS);
        assert(render_data(data_b) == VA_STATUS_SUCCESS);
        assert(av1_end_picture(ctx) == VA_STATUS_SUCCESS);
        EXPECT_TILES(0, "0123456789abcdefghijklmnopqrstuv", 2, 14, 16, 4, 20, 12);
    } else if (!strcmp(name, "order-data-first")) {
        /* Chrome: the frame's data, then one parameter buffer per tile. */
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(1, 3) == VA_STATUS_SUCCESS);
        assert(PARAMS(4, 4) == VA_STATUS_SUCCESS);
        assert(PARAMS(8, 8) == VA_STATUS_SUCCESS);
        assert(av1_end_picture(ctx) == VA_STATUS_SUCCESS);
        EXPECT_TILES(0, "0123456789abcdef", 1, 3, 4, 4, 8, 8);
    } else if (!strcmp(name, "order-data-first-multi")) {
        /* Several elements per parameter buffer bind the same way. */
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(0, 2, 2, 6) == VA_STATUS_SUCCESS);
        assert(PARAMS(8, 8) == VA_STATUS_SUCCESS);
        assert(av1_end_picture(ctx) == VA_STATUS_SUCCESS);
        EXPECT_TILES(0, "0123456789abcdef", 0, 2, 2, 6, 8, 8);
    } else if (!strcmp(name, "order-data-first-repeat")) {
        /* Offsets stay relative to their own data buffer. */
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(0, 8) == VA_STATUS_SUCCESS);
        assert(PARAMS(8, 8) == VA_STATUS_SUCCESS);
        assert(render_data(data_b) == VA_STATUS_SUCCESS);
        assert(PARAMS(0, 16) == VA_STATUS_SUCCESS);
        assert(av1_end_picture(ctx) == VA_STATUS_SUCCESS);
        EXPECT_TILES(0, "0123456789abcdefghijklmnopqrstuv", 0, 8, 8, 8, 16, 16);
    } else if (!strcmp(name, "reject-data-data")) {
        /* Data-first: the first buffer has no parameters of its own. */
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(render_data(data_b) == VA_STATUS_ERROR_INVALID_BUFFER);
    } else if (!strcmp(name, "reject-params-first-data-data")) {
        /* Parameters-first, then a data buffer with none before it: either a
         * second data buffer for the same parameters or a switch to
         * data-first order. Both are ambiguous. */
        assert(PARAMS(0, 16) == VA_STATUS_SUCCESS);
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(render_data(data_b) == VA_STATUS_ERROR_INVALID_BUFFER);
    } else if (!strcmp(name, "reject-trailing-data")) {
        /* The last data-first buffer gets no parameters before EndPicture,
         * even though an earlier group produced a tile. */
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(0, 16) == VA_STATUS_SUCCESS);
        assert(render_data(data_b) == VA_STATUS_SUCCESS);
        assert(av1_end_picture(ctx) == VA_STATUS_ERROR_INVALID_BUFFER);
    } else if (!strcmp(name, "reject-data-only")) {
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(av1_end_picture(ctx) == VA_STATUS_ERROR_INVALID_BUFFER);
    } else if (!strcmp(name, "reject-trailing-params")) {
        assert(PARAMS(0, 16) == VA_STATUS_SUCCESS);
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(0, 16) == VA_STATUS_SUCCESS);
        assert(av1_end_picture(ctx) == VA_STATUS_ERROR_OPERATION_FAILED);
    } else if (!strcmp(name, "reject-range-data-first")) {
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(10, 7) == VA_STATUS_ERROR_INVALID_BUFFER);
    } else if (!strcmp(name, "reject-range-offset")) {
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(17, 0) == VA_STATUS_ERROR_INVALID_BUFFER);
    } else if (!strcmp(name, "reject-range-params-first")) {
        assert(PARAMS(0, 8, 8, 9) == VA_STATUS_SUCCESS);
        assert(render_data(data_a) == VA_STATUS_ERROR_INVALID_BUFFER);
    } else if (!strcmp(name, "reject-range-wrap")) {
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(8, UINT32_MAX - 4) == VA_STATUS_ERROR_INVALID_BUFFER);
    } else {
        fprintf(stderr, "unknown case %s\n", name);
        abort();
    }
    finish();

    /* Nothing reaches the device unless EndPicture succeeded. */
    bool ok = !strncmp(name, "order-", 6);
    assert(requests_queued == (ok ? 1u : 0u) && log_count == requests_queued);
    assert(!codec.pend_valid);
    assert(av1_flush(ctx, NULL) == VA_STATUS_SUCCESS);
    assert(requests_queued == (ok ? 1u : 0u));
}

/* --- tile geometry --- */

static void fill(unsigned int width, unsigned int height, bool sb128,
                     bool uniform, unsigned int cols, unsigned int rows)
{
    picture(0, width, height);
    pic.seq_info_fields.fields.use_128x128_superblock = sb128;
    pic.pic_info_fields.bits.uniform_tile_spacing_flag = uniform;
    pic.tile_cols = cols;
    pic.tile_rows = rows;
}

static VAStatus geometry(void)
{
    codec.va_pic = pic;
    return av1_fill_frame(ctx);
}

static void expect_dim(const uint32_t *starts, const uint32_t *minus_1,
                       unsigned int count, const uint32_t *sbs, uint32_t mi_end,
                       unsigned int sb_shift)
{
    uint32_t start = 0;

    for (unsigned int i = 0; i < count; i++) {
        assert(starts[i] == start << sb_shift);
        assert(minus_1[i] == sbs[i] - 1);
        start += sbs[i];
    }
    assert(starts[count] == mi_end);
}

#define EXPECT_COLS(mi_end, shift, ...) expect_dim(codec.frame.tile_info.mi_col_starts, \
    codec.frame.tile_info.width_in_sbs_minus_1, \
    sizeof((uint32_t[]){ __VA_ARGS__ }) / sizeof(uint32_t), \
    (uint32_t[]){ __VA_ARGS__ }, mi_end, shift)
#define EXPECT_ROWS(mi_end, shift, ...) expect_dim(codec.frame.tile_info.mi_row_starts, \
    codec.frame.tile_info.height_in_sbs_minus_1, \
    sizeof((uint32_t[]){ __VA_ARGS__ }) / sizeof(uint32_t), \
    (uint32_t[]){ __VA_ARGS__ }, mi_end, shift)

static void geometry_case(const char *name)
{
    if (!strcmp(name, "geom-uniform-64")) {
        /* 1080p 4x2, 64x64: 30x17 superblocks; FFmpeg's 7,7,7,5 / 8,7.
         * Chrome leaves the VA arrays at zero, which must be ignored. */
        fill(1920, 1080, false, true, 4, 2);
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(480, 4, 8, 8, 8, 6);
        EXPECT_ROWS(270, 4, 9, 8);
        fill(1920, 1080, false, true, 1, 1);
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(480, 4, 30);
        EXPECT_ROWS(270, 4, 17);
        /* 30 = 15 tiles of 2, the second log2 that yields 15. */
        fill(1920, 1080, false, true, 15, 17);
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(480, 4, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2);
    } else if (!strcmp(name, "geom-uniform-128")) {
        /* 1080p 4x2, 128x128: 15x9 superblocks. */
        fill(1920, 1080, true, true, 4, 2);
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(480, 5, 4, 4, 4, 3);
        EXPECT_ROWS(270, 5, 5, 4);
        /* 4096x2304: one 32x18 tile is exactly MAX_TILE_AREA. */
        fill(4096, 2304, true, true, 1, 1);
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(1024, 5, 32);
        EXPECT_ROWS(576, 5, 18);
    } else if (!strcmp(name, "geom-nonuniform-64")) {
        /* The last size is derived from the remainder, not the VA array. */
        fill(1920, 1080, false, false, 3, 2);
        pic.width_in_sbs_minus_1[0] = 9;
        pic.width_in_sbs_minus_1[1] = 4;
        pic.width_in_sbs_minus_1[2] = 63;
        pic.height_in_sbs_minus_1[0] = 4;
        pic.height_in_sbs_minus_1[1] = 0;
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(480, 4, 10, 5, 15);
        EXPECT_ROWS(270, 4, 5, 12);
    } else if (!strcmp(name, "geom-nonuniform-128")) {
        /* 2160p, 128x128: 30x17 superblocks, widest tile 20 (max 32). */
        fill(3840, 2160, true, false, 2, 3);
        pic.width_in_sbs_minus_1[0] = 19;
        pic.height_in_sbs_minus_1[0] = 5;
        pic.height_in_sbs_minus_1[1] = 5;
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(960, 5, 20, 10);
        EXPECT_ROWS(540, 5, 6, 6, 5);
    } else if (!strcmp(name, "geom-uniform-impossible")) {
        /* 30 superblocks: log2 0..6 give 1, 2, 4, 8, 15, 30, 30 tiles. The
         * VA arrays must not be used instead. */
        static const unsigned int counts[] = { 3, 5, 6, 7, 9, 14, 16, 29 };
        for (unsigned int i = 0; i < sizeof(counts) / sizeof(counts[0]); i++) {
            fill(1920, 1080, false, true, counts[i], 1);
            for (unsigned int c = 0; c < 63; c++)
                pic.width_in_sbs_minus_1[c] = 0;
            assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        }
        fill(1920, 1080, false, true, 1, 3); /* 17 rows: 1, 2, 4, 6, 9, 17 */
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        for (unsigned int i = 0; i < 4; i++) {
            static const unsigned int ok[] = { 1, 2, 4, 8 };
            fill(1920, 1080, false, true, ok[i], 1);
            assert(geometry() == VA_STATUS_SUCCESS);
        }
    } else if (!strcmp(name, "geom-exhausted")) {
        /* The first column takes all 30 superblocks. */
        fill(1920, 1080, false, false, 3, 1);
        pic.width_in_sbs_minus_1[0] = 29;
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        /* Two columns of 15 leave nothing for the third. */
        fill(1920, 1080, false, false, 3, 1);
        pic.width_in_sbs_minus_1[0] = 14;
        pic.width_in_sbs_minus_1[1] = 14;
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        /* Rows: 17 superblocks, first row 17. */
        fill(1920, 1080, false, false, 1, 2);
        pic.height_in_sbs_minus_1[0] = 16;
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        /* More tiles than superblocks, in either mode. */
        fill(64, 64, false, false, 2, 1);
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        fill(64, 64, false, true, 1, 2);
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        /* One superblock left for the last tile is still valid. */
        fill(1920, 1080, false, false, 3, 1);
        pic.width_in_sbs_minus_1[0] = 14;
        pic.width_in_sbs_minus_1[1] = 13;
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(480, 4, 15, 14, 1);
    } else if (!strcmp(name, "geom-raw-counts")) {
        static const unsigned int bad[] = { 0, 65, 128, 255 };
        for (unsigned int i = 0; i < 4; i++) {
            fill(1920, 1080, false, true, bad[i], 1);
            assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
            fill(1920, 1080, false, true, 1, bad[i]);
            assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        }
        /* 64 columns are allowed when the frame has 64 superblocks. */
        fill(4096, 64, false, true, 64, 1);
        assert(geometry() == VA_STATUS_SUCCESS);
        assert(codec.frame.tile_info.tile_cols == 64);
        assert(codec.frame.tile_info.mi_col_starts[64] == 1024);
        /* More tiles than the tile group control can carry. */
        fill(4096, 4096, false, true, 64, 16);
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        /* context_update_tile_id must name one of the tiles. */
        fill(1920, 1080, false, true, 4, 2);
        pic.context_update_tile_id = 8;
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        pic.context_update_tile_id = 7;
        assert(geometry() == VA_STATUS_SUCCESS);
    } else if (!strcmp(name, "geom-width")) {
        /* MAX_TILE_WIDTH 4096: 64 superblocks of 64, 32 of 128. */
        fill(4096, 64, false, true, 1, 1);
        assert(geometry() == VA_STATUS_SUCCESS);
        fill(4160, 64, false, true, 1, 1);
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        fill(4224, 128, true, true, 1, 1);
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        /* 65x2 superblocks: two rows meet minLog2Tiles, but one 65-SB
         * column is below minLog2TileCols. Two columns are legal. */
        fill(4160, 128, false, true, 1, 2);
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        fill(4160, 128, false, true, 2, 1);
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(1040, 4, 33, 32);
        fill(8192, 64, false, false, 2, 1);
        pic.width_in_sbs_minus_1[0] = 64; /* 65 + 63 */
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        pic.width_in_sbs_minus_1[0] = 63;
        assert(geometry() == VA_STATUS_SUCCESS);
    } else if (!strcmp(name, "geom-area")) {
        /* MAX_TILE_AREA 4096x2304: 2304 superblocks of 64, 576 of 128. */
        fill(4096, 2304, false, true, 1, 1);
        assert(geometry() == VA_STATUS_SUCCESS);
        fill(4096, 2368, false, true, 1, 1);
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        fill(4096, 2432, true, true, 1, 1);
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        fill(4096, 4608, true, true, 1, 2);
        assert(geometry() == VA_STATUS_SUCCESS);
        /* Non-uniform, 128x38 superblocks, two 64-SB columns: area 4864,
         * minLog2Tiles 2, so rows get (4864 >> 3) / 64 = 9 superblocks. */
        fill(8192, 2432, false, false, 2, 2);
        pic.width_in_sbs_minus_1[0] = 63;
        pic.height_in_sbs_minus_1[0] = 35; /* 36 + 2 */
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        fill(8192, 2432, false, false, 2, 5);
        pic.width_in_sbs_minus_1[0] = 63;
        for (unsigned int i = 0; i < 4; i++)
            pic.height_in_sbs_minus_1[i] = 8;
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(2048, 4, 64, 64);
        EXPECT_ROWS(608, 4, 9, 9, 9, 9, 2);
        /* One superblock over the ceiling, in an explicit row. */
        pic.height_in_sbs_minus_1[0] = 9;
        pic.height_in_sbs_minus_1[3] = 7;
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        /* ... and in the derived final row: 9, 9, 9, 11. */
        fill(8192, 2432, false, false, 2, 4);
        pic.width_in_sbs_minus_1[0] = 63;
        for (unsigned int i = 0; i < 3; i++)
            pic.height_in_sbs_minus_1[i] = 8;
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        /* A derived final column wider than MAX_TILE_WIDTH. */
        fill(8192, 64, false, false, 2, 1);
        pic.width_in_sbs_minus_1[0] = 62; /* 63 + 65 */
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
    } else if (!strcmp(name, "geom-uniform-edge")) {
        /* 7744x2376, 64x64: 121x38 superblocks, the last row partial
         * (2376 / 4 = 594 MI, not 38 * 16 = 608). minLog2TileCols and
         * minLog2Tiles are both 1, so 2 columns by 1 row is legal although
         * 61 x 38 superblocks exceed 2304: the samples (3904x2376) do not. */
        fill(7744, 2376, false, true, 2, 1);
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(1936, 4, 61, 60);
        EXPECT_ROWS(594, 4, 38);
        /* One column is below minLog2TileCols. */
        fill(7744, 2376, false, true, 1, 1);
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        /* 4096x2368 (64x37): one column, so TileRowsLog2 starts at 1. */
        fill(4096, 2368, false, true, 1, 2);
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_ROWS(592, 4, 19, 18);
        fill(4096, 2368, false, true, 2, 1);
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(1024, 4, 32, 32);
    } else if (!strcmp(name, "geom-superres")) {
        /* Malformed superres denominator: (15 * 8 + 255 / 2) / 255 == 0,
         * which previously divided by zero in av1_uniform_log2(). */
        fill(15, 16, false, true, 1, 1);
        pic.pic_info_fields.bits.use_superres = 1;
        pic.superres_scale_denominator = 255;
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        pic.superres_scale_denominator = 17;
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        pic.superres_scale_denominator = 8;
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        pic.superres_scale_denominator = 0;
        assert(geometry() == VA_STATUS_ERROR_INVALID_PARAMETER);
        /* Valid superres denominators [9..16] scale coded width cleanly. */
        fill(128, 64, false, true, 1, 1);
        pic.pic_info_fields.bits.use_superres = 1;
        pic.superres_scale_denominator = 16; /* coded width = 64 (1 SB) */
        assert(geometry() == VA_STATUS_SUCCESS);
        EXPECT_COLS(16, 4, 1);
        assert(codec.frame.frame_width_minus_1 == 63);
        fill(16, 16, false, true, 1, 1);
        pic.pic_info_fields.bits.use_superres = 1;
        pic.superres_scale_denominator = 9;
        assert(geometry() == VA_STATUS_SUCCESS);
    } else if (!strcmp(name, "geom-end-picture")) {
        /* The rejection reaches vaEndPicture and nothing is queued. */
        fill(1920, 1080, false, true, 5, 1);
        pic.current_frame = sid[0];
        begin();
        assert(render_pic() == VA_STATUS_ERROR_INVALID_PARAMETER);
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(0, 16) == VA_STATUS_SUCCESS);
        assert(av1_end_picture(ctx) == VA_STATUS_ERROR_INVALID_PARAMETER);
        finish();
        assert(!requests_queued && !log_count && !codec.pend_valid);
        /* The next picture starts clean. */
        picture(1, 64, 64);
        begin();
        assert(render_pic() == VA_STATUS_SUCCESS);
        assert(render_data(data_a) == VA_STATUS_SUCCESS);
        assert(PARAMS(0, 16) == VA_STATUS_SUCCESS);
        assert(av1_end_picture(ctx) == VA_STATUS_SUCCESS);
        finish();
        assert(requests_queued == 1);
    } else {
        fprintf(stderr, "unknown case %s\n", name);
        abort();
    }
}

/* --- public entry points: the render error latch --- */

static VABufferID create(VABufferType type, unsigned int size,
                         unsigned int count, void *data)
{
    VABufferID id;

    assert(v4l2r_CreateBuffer(&va, ctx->id, type, size, count, data, &id) ==
           VA_STATUS_SUCCESS);
    return id;
}

static void public_case(void)
{
    VASliceParameterBufferAV1 good = { .slice_data_size = 16 };
    /* The first element binds, the second overruns the data buffer. */
    VASliceParameterBufferAV1 bad[2] = {
        { .slice_data_offset = 0, .slice_data_size = 8 },
        { .slice_data_offset = 10, .slice_data_size = 7, .tile_column = 1 },
    };
    struct v4l2r_surface *s0 = V4L2R_SURFACE(&drv, sid[0]);
    VABufferID pic_buf, data_buf, good_buf, bad_buf, list[3];

    picture(0, 128, 64);
    pic.tile_cols = 2;
    pic_buf = create(VAPictureParameterBufferType, sizeof(pic), 1, &pic);
    data_buf = create(VASliceDataBufferType, 16, 1, data_a);
    good_buf = create(VASliceParameterBufferType, sizeof(good), 1, &good);
    bad_buf = create(VASliceParameterBufferType, sizeof(bad[0]), 2, bad);

    /* A valid prefix in the same call, then the failing buffer. */
    assert(v4l2r_BeginPicture(&va, ctx->id, sid[0]) == VA_STATUS_SUCCESS);
    list[0] = pic_buf;
    list[1] = data_buf;
    list[2] = bad_buf;
    assert(v4l2r_RenderPicture(&va, ctx->id, list, 3) ==
           VA_STATUS_ERROR_INVALID_BUFFER);
    /* The error is latched: valid buffers no longer reach the codec. */
    assert(v4l2r_RenderPicture(&va, ctx->id, &good_buf, 1) ==
           VA_STATUS_ERROR_INVALID_BUFFER);
    assert(v4l2r_EndPicture(&va, ctx->id) == VA_STATUS_ERROR_INVALID_BUFFER);
    assert(!ctx->in_picture && !ctx->pic.target && !ctx->failed);
    assert(s0->decode_status == VA_STATUS_ERROR_INVALID_BUFFER);
    assert(!requests_queued && !log_count && !codec.pend_valid);
    /* A second EndPicture has no open picture. */
    assert(v4l2r_EndPicture(&va, ctx->id) == VA_STATUS_ERROR_OPERATION_FAILED);

    /* The next picture starts clean: one tile, none from the failed one. */
    pic.current_frame = sid[1];
    pic.tile_cols = 1;
    pic.frame_width_minus1 = 63;
    assert(v4l2r_DestroyBuffer(&va, pic_buf) == VA_STATUS_SUCCESS);
    pic_buf = create(VAPictureParameterBufferType, sizeof(pic), 1, &pic);
    assert(v4l2r_BeginPicture(&va, ctx->id, sid[1]) == VA_STATUS_SUCCESS);
    list[0] = pic_buf;
    list[1] = data_buf;
    list[2] = good_buf;
    assert(v4l2r_RenderPicture(&va, ctx->id, list, 3) == VA_STATUS_SUCCESS);
    assert(v4l2r_EndPicture(&va, ctx->id) == VA_STATUS_SUCCESS);
    assert(requests_queued == 1 && log_count == 1 && !ctx->failed);
    assert(fifo_cap[0] == 1);
    EXPECT_TILES(0, "0123456789abcdef", 0, 16);

    assert(v4l2r_DestroyBuffer(&va, pic_buf) == VA_STATUS_SUCCESS);
    assert(v4l2r_DestroyBuffer(&va, data_buf) == VA_STATUS_SUCCESS);
    assert(v4l2r_DestroyBuffer(&va, good_buf) == VA_STATUS_SUCCESS);
    assert(v4l2r_DestroyBuffer(&va, bad_buf) == VA_STATUS_SUCCESS);
}

/* --- EndPicture submission policy --- */

static void decode_one(unsigned int target)
{
    picture(target, 64, 64);
    if (target)
        for (unsigned int i = 0; i < 8; i++)
            pic.ref_frame_map[i] = sid[target - 1];
    pic.pic_info_fields.bits.frame_type = target ? 1 : 0;
    begin();
    assert(render_pic() == VA_STATUS_SUCCESS);
    assert(render_data(data_a) == VA_STATUS_SUCCESS);
    assert(PARAMS(0, 16) == VA_STATUS_SUCCESS);
    assert(av1_end_picture(ctx) == VA_STATUS_SUCCESS);
    finish();
}

static const struct v4l2_ctrl_av1_frame *frame(unsigned int n)
{
    assert(n < log_count);
    for (unsigned int i = 0; i < log_[n].count; i++)
        if (log_[n].ctrl[i].id == V4L2_CID_STATELESS_AV1_FRAME)
            return log_[n].ctrl[i].data;
    abort();
}

static void submit_case(bool immediate)
{
    struct v4l2r_surface *s0 = V4L2R_SURFACE(&drv, sid[0]);

    decode_one(0);
    if (immediate) {
        /* Queued at EndPicture with the held-frame fallback mask. */
        assert(requests_queued == 1 && !codec.pend_valid);
        assert(frame(0)->refresh_frame_flags == 0xff);
    } else {
        assert(!requests_queued && codec.pend_valid);
        assert(codec.pend_pic.target == s0);
    }
    decode_one(1);
    decode_one(2);
    if (immediate) {
        assert(requests_queued == 3 && !codec.pend_valid);
    } else {
        /* Each picture parameter buffer released the previous frame with
         * the mask read from its DPB (inter: the slots that hold it). */
        assert(requests_queued == 2 && codec.pend_valid);
        assert(frame(0)->refresh_frame_flags == 0xff);
        assert(frame(1)->refresh_frame_flags == 0xff);
    }

    /* Reading a surface or flushing never submits a frame twice. */
    assert(av1_flush(ctx, s0) == VA_STATUS_SUCCESS);
    assert(av1_flush(ctx, NULL) == VA_STATUS_SUCCESS);
    assert(requests_queued == 3 && log_count == 3 && !codec.pend_valid);
    assert(av1_flush(ctx, NULL) == VA_STATUS_SUCCESS);
    assert(requests_queued == 3 && log_count == 3);
    for (unsigned int n = 0; n < 3; n++) {
        assert(fifo_cap[n] == n);
        EXPECT_TILES(n, "0123456789abcdef", 0, 16);
        assert(frame(n)->frame_type == (n ? 1 : 0));
    }
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const char *name = argv[1];

    setup(strcmp(name, "submit-deferred") != 0);
    if (!strcmp(name, "submit-immediate") || !strcmp(name, "submit-deferred"))
        submit_case(!strcmp(name, "submit-immediate"));
    else if (!strcmp(name, "public-render-error"))
        public_case();
    else if (!strncmp(name, "geom-", 5))
        geometry_case(name);
    else
        order_case(name);
    teardown();
    printf("PASS %s\n", name);
    return 0;
}
