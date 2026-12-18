/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Offline verification that surfaces carrying an internal AV1 film-grain
 * scaler backing (fgs_backing) can be recycled as decode targets in MMAP
 * and mismatched-DMABUF contexts, while genuine early-exported surfaces
 * (fgs_backing == false) keep their layout protection. */
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <unistd.h>
#include "v4l2_request.h"

static unsigned int create_bufs_calls;
static unsigned int dqbuf_cap_calls;
static unsigned int dqbuf_out_calls;
static uint32_t next_created_index;

int __wrap_ioctl(int fd, unsigned long request, ...)
{
    (void)fd;
    va_list ap;
    va_start(ap, request);
    void *arg = va_arg(ap, void *);
    va_end(ap);

    switch (request) {
    case VIDIOC_QUERYCAP: {
        struct v4l2_capability *cap = arg;
        cap->capabilities = V4L2_CAP_VIDEO_M2M_MPLANE;
        return 0;
    }
    case VIDIOC_G_FMT:
    case VIDIOC_S_FMT: {
        struct v4l2_format *fmt = arg;
        if (V4L2_TYPE_IS_MULTIPLANAR(fmt->type)) {
            struct v4l2_pix_format_mplane *pix = &fmt->fmt.pix_mp;
            if (!pix->num_planes)
                pix->num_planes = 1;
            if (!pix->plane_fmt[0].bytesperline)
                pix->plane_fmt[0].bytesperline = pix->width;
            if (!pix->plane_fmt[0].sizeimage)
                pix->plane_fmt[0].sizeimage =
                    pix->plane_fmt[0].bytesperline * pix->height * 3 / 2;
        }
        return 0;
    }
    case VIDIOC_REQBUFS: {
        struct v4l2_requestbuffers *rb = arg;
        if (rb->count > 0 && rb->count > V4L2R_FGS_SLOTS)
            rb->count = V4L2R_FGS_SLOTS;
        return 0;
    }
    case VIDIOC_CREATE_BUFS: {
        struct v4l2_create_buffers *cb = arg;
        create_bufs_calls++;
        cb->index = next_created_index++;
        return 0;
    }
    case VIDIOC_QUERYBUF: {
        struct v4l2_buffer *buf = arg;
        if (V4L2_TYPE_IS_MULTIPLANAR(buf->type)) {
            buf->length = 1;
            buf->m.planes[0].length = 64 * 64 * 3 / 2;
            buf->m.planes[0].m.mem_offset = 0;
        } else {
            buf->length = 64 * 64 * 3 / 2;
        }
        return 0;
    }
    case VIDIOC_EXPBUF: {
        struct v4l2_exportbuffer *eb = arg;
        int expfd = open("/dev/null", O_RDWR | O_CLOEXEC);
        if (expfd < 0)
            return -1;
        eb->fd = expfd;
        return 0;
    }
    case VIDIOC_STREAMON:
    case VIDIOC_STREAMOFF:
    case VIDIOC_QBUF:
        return 0;
    case VIDIOC_DQBUF: {
        struct v4l2_buffer *buf = arg;
        buf->index = 0;
        buf->flags = 0;
        if (buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
            dqbuf_cap_calls++;
        else if (buf->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
            dqbuf_out_calls++;
        return 0;
    }
    default:
        errno = ENOTTY;
        return -1;
    }
}

static void init_mock_driver(struct v4l2r_driver *drv)
{
    memset(drv, 0, sizeof(*drv));
    drv->nb_decoders = 1;
    drv->encoders_probed = true;
    pthread_mutex_init(&drv->mutex, NULL);
    drv->converter_probed = true;
    drv->has_converter = true;
    snprintf(drv->decoders[0].video_path, sizeof(drv->decoders[0].video_path),
             "/dev/null");
    drv->decoders[0].pixelformats[0] = V4L2_PIX_FMT_NV12;
    drv->decoders[0].nb_pixelformats = 1;
    snprintf(drv->converter.video_path, sizeof(drv->converter.video_path),
             "/dev/null");
    drv->converter.pixelformats[0] = V4L2_PIX_FMT_NV12;
    drv->converter.nb_pixelformats = 1;
}

static void init_mock_context(struct v4l2r_context *ctx,
                              struct v4l2r_driver *drv,
                              enum v4l2_memory capture_memory,
                              uint32_t capture_pixfmt)
{
    memset(ctx, 0, sizeof(*ctx));
    pthread_mutex_init(&ctx->mutex, NULL);
    ctx->drv = drv;
    ctx->decoder = &drv->decoders[0];
    ctx->video_fd = open("/dev/null", O_RDWR | O_CLOEXEC);
    assert(ctx->video_fd >= 0);
    ctx->media_fd = -1;
    ctx->streaming = true;
    ctx->capture_memory = capture_memory;
    ctx->picture_width = 64;
    ctx->picture_height = 64;
    ctx->capture_format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    ctx->capture_format.fmt.pix_mp.pixelformat = capture_pixfmt;
    ctx->capture_format.fmt.pix_mp.width = 64;
    ctx->capture_format.fmt.pix_mp.height = 64;
    ctx->capture_format.fmt.pix_mp.num_planes = 1;
    ctx->capture_format.fmt.pix_mp.plane_fmt[0].bytesperline = 64;
    ctx->capture_format.fmt.pix_mp.plane_fmt[0].sizeimage = 64 * 64 * 3 / 2;
    for (unsigned int i = 0; i < V4L2R_MAX_CAPTURE_BUFFERS; i++) {
        for (unsigned int p = 0; p < VIDEO_MAX_PLANES; p++)
            ctx->captures[i].dmabuf_fd[p] = -1;
    }
}

static void cleanup_mock_context(struct v4l2r_context *ctx)
{
    v4l2r_fgs_destroy(ctx);
    for (unsigned int i = 0; i < ctx->nb_captures; i++) {
        for (unsigned int p = 0; p < VIDEO_MAX_PLANES; p++) {
            if (ctx->captures[i].dmabuf_fd[p] >= 0)
                close(ctx->captures[i].dmabuf_fd[p]);
        }
    }
    if (ctx->video_fd >= 0)
        close(ctx->video_fd);
    pthread_mutex_destroy(&ctx->mutex);
    pthread_mutex_destroy(&ctx->drv->mutex);
}

/* Case 1: MMAP decode context reuses a surface that previously held an
 * internal FGS scaler backing (both unexported FFmpeg-style and post-FGS
 * exported mpv-style), including waiting for an in-flight async FGS job. */
static void test_mmap_reuse_fgs_surface(bool mark_exported)
{
    struct v4l2r_driver drv;
    struct v4l2r_context ctx;
    struct v4l2r_surface src = {
        .id = 1,
        .width = 64,
        .height = 64,
        .capture_index = 0,
        .decode_status = VA_STATUS_SUCCESS,
    };
    struct v4l2r_surface dst = {
        .id = 2,
        .width = 64,
        .height = 64,
        .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };

    create_bufs_calls = 0;
    dqbuf_cap_calls = 0;
    dqbuf_out_calls = 0;
    next_created_index = 1;

    init_mock_driver(&drv);
    init_mock_context(&ctx, &drv, V4L2_MEMORY_MMAP, V4L2_PIX_FMT_NV12);
    src.ctx = &ctx;
    dst.ctx = &ctx;

    /* Pre-populate capture buffer #0 for src so v4l2r_fgs_run can export it. */
    ctx.nb_captures = 1;
    ctx.captures[0].surface = &src;
    ctx.captures[0].nb_planes = 1;
    ctx.captures[0].plane_size[0] = 64 * 64 * 3 / 2;
    ctx.captures[0].dmabuf_fd[0] = open("/dev/null", O_RDWR | O_CLOEXEC);
    assert(ctx.captures[0].dmabuf_fd[0] >= 0);

    /* Run async FGS into dst (uses non-request M2M fallback since converter
     * has no AV1 film grain control in this mock, still 4-slot async). */
    VAStatus st = v4l2r_fgs_schedule(&ctx, &src, &dst, NULL, false);
    assert(st == VA_STATUS_SUCCESS);
    assert(dst.fgs_pending);

    if (mark_exported) {
        st = v4l2r_fgs_wait(&dst);
        assert(st == VA_STATUS_SUCCESS);
        assert(!dst.fgs_pending);
        assert(dst.backing != NULL);
        assert(dst.backing->fgs_backing);
        dst.backing->exported = true;
    }

    /* Now recycle dst as a decode target in the MMAP context. */
    st = v4l2r_context_bind_surface(&ctx, &dst);
    assert(st == VA_STATUS_SUCCESS);
    assert(!dst.fgs_pending);
    assert(dqbuf_cap_calls == 1);
    assert(dqbuf_out_calls == 1);
    assert(dst.backing == NULL);
    assert(dst.capture_index >= 0);

    v4l2r_surface_free_backing(&dst);
    cleanup_mock_context(&ctx);
}

/* Case 2: Genuine early-exported non-FGS surface (fgs_backing == false) is
 * still rejected in an MMAP context instead of silently freeing the client's
 * pre-exported backing. */
static void test_mmap_preserves_early_export_rejection(void)
{
    struct v4l2r_driver drv;
    struct v4l2r_context ctx;
    struct v4l2r_surface surf = {
        .id = 3,
        .width = 64,
        .height = 64,
        .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };

    init_mock_driver(&drv);
    init_mock_context(&ctx, &drv, V4L2_MEMORY_MMAP, V4L2_PIX_FMT_NV12);

    VAStatus st = v4l2r_surface_alloc_backing(&drv, &surf);
    assert(st == VA_STATUS_SUCCESS);
    assert(surf.backing != NULL);
    assert(!surf.backing->fgs_backing);
    surf.backing->exported = true;

    st = v4l2r_context_bind_surface(&ctx, &surf);
    assert(st != VA_STATUS_SUCCESS);
    assert(surf.backing != NULL);

    v4l2r_surface_free_backing(&surf);
    cleanup_mock_context(&ctx);
}

/* Case 3: DMABUF decode context with mismatched pixelformat (e.g. AX12)
 * releases an unexported internal FGS backing (NV12) and allocates a
 * capture-matching backing. */
static void test_dmabuf_replaces_mismatched_fgs_backing(void)
{
    struct v4l2r_driver drv;
    struct v4l2r_context ctx;
    struct v4l2r_surface surf = {
        .id = 4,
        .width = 64,
        .height = 64,
        .capture_index = -1,
        .decode_status = VA_STATUS_SUCCESS,
    };

    next_created_index = 0;
    init_mock_driver(&drv);
    drv.decoders[0].pixelformats[0] = v4l2_fourcc('A', 'X', '1', '2');
    init_mock_context(&ctx, &drv, V4L2_MEMORY_DMABUF,
                      v4l2_fourcc('A', 'X', '1', '2'));

    VAStatus st = v4l2r_surface_alloc_scaler_backing(&drv, &surf,
                                                     V4L2_PIX_FMT_NV12,
                                                     64, 64, 64, 64 * 64 * 3 / 2);
    assert(st == VA_STATUS_SUCCESS);
    assert(surf.backing != NULL);
    assert(surf.backing->fgs_backing);
    assert(!surf.backing->exported);

    st = v4l2r_context_bind_surface(&ctx, &surf);
    assert(st == VA_STATUS_SUCCESS);
    assert(surf.backing != NULL);
    assert(!surf.backing->fgs_backing);
    assert(surf.backing->pixelformat == v4l2_fourcc('A', 'X', '1', '2'));
    assert(surf.capture_index >= 0);

    v4l2r_surface_free_backing(&surf);
    cleanup_mock_context(&ctx);
}

int main(void)
{
    struct rlimit core = { 0, 0 };
    assert(!setrlimit(RLIMIT_CORE, &core));

    test_mmap_reuse_fgs_surface(false);
    test_mmap_reuse_fgs_surface(true);
    test_mmap_preserves_early_export_rejection();
    test_dmabuf_replaces_mismatched_fgs_backing();
    return 0;
}
