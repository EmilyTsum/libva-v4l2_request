/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Main10 RT-format negotiation, P010->NV12 converter discovery, and pinned
 * backing validation on a native-P010 mock decoder. Verifies that:
 *  1. A Main10 config created with VA_RT_FORMAT_YUV420 and an 8-bit NV12
 *     surface exported before first decode negotiates NV12 on CAPTURE and
 *     binds in DMABUF mode without failing the context.
 *  2. A Main10 config created with VA_RT_FORMAT_YUV420_10 and a 10-bit P010
 *     surface (both pre-exported DMABUF and default MMAP) keeps the direct
 *     native P010 CAPTURE path.
 *  3. A Main10 config created with no explicit RT format (YUV420 | YUV420_10)
 *     honors a pre-exported 8-bit NV12 surface backing and negotiates NV12.
 *  4. A P010-only decoder paired with a P010->NV12-only converter (no other
 *     non-VA-fourcc input) discovers the converter and converts in place into
 *     a compatible client-owned linear NV12 PRIME2 surface.
 *  5. A linear 64x64 PRIME2 NV12 import with 2 separate objects (Y=4096,
 *     UV=2048, pitch 64) fails bind cleanly instead of freeing or replacing
 *     the client-owned backing when the converter requires single-plane NV12. */
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/resource.h>
#include <stdlib.h>
#include <unistd.h>
#include <linux/media.h>
#include <drm_fourcc.h>
#include <va/va_drmcommon.h>
#include "v4l2_request.h"

#if HAVE_V4L2_PIX_FMT_P010 && HAVE_V4L2_CTRL_HEVC

#define MOCK_CONVERTER_PATH "/dev/video1"
#define MOCK_PRIMARY_CONVERTER_PATH "/dev/video2"
#define MAX_TRACKED_FDS 1024

int __real_access(const char *pathname, int mode);
int __real_open(const char *pathname, int flags, ...);
int __real_open64(const char *pathname, int flags, ...);
int __real___open_2(const char *pathname, int flags);
int __real___open64_2(const char *pathname, int flags);
int __real_close(int fd);
int __real_poll(struct pollfd *fds, nfds_t nfds, int timeout);

static bool mock_decoder_p010_only;
static bool mock_converter_enabled;
static bool mock_converter_extra_nv16;
static bool mock_primary_converter_enabled;
static int conv_fd_kind[MAX_TRACKED_FDS];

static struct v4l2_format current_output_fmt;
static struct v4l2_format current_capture_fmt;
static struct v4l2_format conv_output_fmt;
static struct v4l2_format conv_capture_fmt;
static uint32_t next_capture_index;
static unsigned int conv_qbuf_out_count;
static unsigned int conv_qbuf_cap_count;
static int conv_last_cap_fd;
static uint32_t conv_last_cap_index;
static bool conv_dqbuf_ready;

static bool is_conv_fd(int fd)
{
    return fd >= 0 && fd < MAX_TRACKED_FDS && conv_fd_kind[fd] != 0;
}

static void fill_pix_mp(struct v4l2_pix_format_mplane *pix)
{
    uint32_t bpp = pix->pixelformat == V4L2_PIX_FMT_P010 ? 2 : 1;

    pix->num_planes = 1;
    if (!pix->width)
        pix->width = 64;
    if (!pix->height)
        pix->height = 64;
    pix->plane_fmt[0].bytesperline = pix->width * bpp;
    pix->plane_fmt[0].sizeimage =
        pix->plane_fmt[0].bytesperline * pix->height * 3 / 2;
}

static void reset_mock_device(void)
{
    memset(conv_fd_kind, 0, sizeof(conv_fd_kind));

    memset(&current_output_fmt, 0, sizeof(current_output_fmt));
    current_output_fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    current_output_fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_HEVC_SLICE;
    current_output_fmt.fmt.pix_mp.width = 64;
    current_output_fmt.fmt.pix_mp.height = 64;
    current_output_fmt.fmt.pix_mp.num_planes = 1;
    current_output_fmt.fmt.pix_mp.plane_fmt[0].sizeimage = 1024 * 1024;

    /* Default the CAPTURE queue to P010 so a naive fallback picks P010. */
    memset(&current_capture_fmt, 0, sizeof(current_capture_fmt));
    current_capture_fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    current_capture_fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_P010;
    current_capture_fmt.fmt.pix_mp.width = 64;
    current_capture_fmt.fmt.pix_mp.height = 64;
    fill_pix_mp(&current_capture_fmt.fmt.pix_mp);

    memset(&conv_output_fmt, 0, sizeof(conv_output_fmt));
    memset(&conv_capture_fmt, 0, sizeof(conv_capture_fmt));
    next_capture_index = 0;
    conv_qbuf_out_count = 0;
    conv_qbuf_cap_count = 0;
    conv_last_cap_fd = -1;
    conv_last_cap_index = 0;
    conv_dqbuf_ready = false;
}

int __wrap_access(const char *pathname, int mode)
{
    if (pathname && strncmp(pathname, "/dev/video", 10) == 0) {
        if (mock_converter_enabled && strcmp(pathname, MOCK_CONVERTER_PATH) == 0)
            return 0;
        if (mock_primary_converter_enabled &&
            strcmp(pathname, MOCK_PRIMARY_CONVERTER_PATH) == 0)
            return 0;
        errno = ENOENT;
        return -1;
    }
    return __real_access(pathname, mode);
}

static int open_maybe_conv(const char *pathname, int flags, mode_t mode, bool has_mode)
{
    if (pathname &&
        ((mock_converter_enabled && strcmp(pathname, MOCK_CONVERTER_PATH) == 0) ||
         (mock_primary_converter_enabled &&
          strcmp(pathname, MOCK_PRIMARY_CONVERTER_PATH) == 0))) {
        int fd = __real_open("/dev/null", O_RDWR | O_CLOEXEC);

        if (fd >= 0 && fd < MAX_TRACKED_FDS)
            conv_fd_kind[fd] =
                strcmp(pathname, MOCK_PRIMARY_CONVERTER_PATH) == 0 ? 2 : 1;
        return fd;
    }
    return has_mode ? __real_open(pathname, flags, mode) :
                      __real_open(pathname, flags);
}

int __wrap_open(const char *pathname, int flags, ...)
{
    mode_t mode = 0;
    bool has_mode = (flags & O_CREAT) != 0;

    if (has_mode) {
        va_list ap;
        va_start(ap, flags);
        mode = (mode_t)va_arg(ap, int);
        va_end(ap);
    }
    return open_maybe_conv(pathname, flags, mode, has_mode);
}

int __wrap_open64(const char *pathname, int flags, ...)
{
    mode_t mode = 0;
    bool has_mode = (flags & O_CREAT) != 0;

    if (has_mode) {
        va_list ap;
        va_start(ap, flags);
        mode = (mode_t)va_arg(ap, int);
        va_end(ap);
    }
    return open_maybe_conv(pathname, flags, mode, has_mode);
}

int __wrap___open_2(const char *pathname, int flags)
{
    return open_maybe_conv(pathname, flags, 0, false);
}

int __wrap___open64_2(const char *pathname, int flags)
{
    return open_maybe_conv(pathname, flags, 0, false);
}

int __wrap_close(int fd)
{
    if (fd >= 0 && fd < MAX_TRACKED_FDS)
        conv_fd_kind[fd] = 0;
    return __real_close(fd);
}

int __wrap_poll(struct pollfd *fds, nfds_t nfds, int timeout)
{
    if (nfds == 1 && is_conv_fd(fds[0].fd)) {
        fds[0].revents = fds[0].events;
        return 1;
    }
    return __real_poll(fds, nfds, timeout);
}

static int conv_ioctl(int fd, unsigned long request, void *arg)
{
    switch (request) {
    case VIDIOC_QUERYCAP: {
        struct v4l2_capability *cap = arg;

        memset(cap, 0, sizeof(*cap));
        snprintf((char *)cap->driver, sizeof(cap->driver), "mock-conv");
        snprintf((char *)cap->card, sizeof(cap->card),
                 conv_fd_kind[fd] == 2 ? "mock-primary-conv" : "mock-p010-conv");
        cap->capabilities = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING |
                            V4L2_CAP_DEVICE_CAPS;
        cap->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
        return 0;
    }

    case VIDIOC_ENUM_FMT: {
        struct v4l2_fmtdesc *desc = arg;

        if (desc->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            if (desc->index == 0) {
                desc->pixelformat = V4L2_PIX_FMT_P010;
                return 0;
            }
            if (conv_fd_kind[fd] == 2 && desc->index == 1) {
                desc->pixelformat = V4L2_PIX_FMT_NV16;
                return 0;
            }
            if (mock_converter_extra_nv16 && desc->index == 1) {
                desc->pixelformat = V4L2_PIX_FMT_NV16;
                return 0;
            }
            errno = EINVAL;
            return -1;
        }
        if (desc->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
            if (desc->index == 0) {
                desc->pixelformat = V4L2_PIX_FMT_NV12;
                return 0;
            }
            errno = EINVAL;
            return -1;
        }
        errno = EINVAL;
        return -1;
    }

    case VIDIOC_S_FMT: {
        struct v4l2_format *fmt = arg;

        if (fmt->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            if (fmt->fmt.pix_mp.pixelformat != V4L2_PIX_FMT_P010) {
                errno = EINVAL;
                return -1;
            }
            fill_pix_mp(&fmt->fmt.pix_mp);
            conv_output_fmt = *fmt;
            return 0;
        }
        if (fmt->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
            if (fmt->fmt.pix_mp.pixelformat != V4L2_PIX_FMT_NV12) {
                errno = EINVAL;
                return -1;
            }
            fill_pix_mp(&fmt->fmt.pix_mp);
            conv_capture_fmt = *fmt;
            return 0;
        }
        errno = EINVAL;
        return -1;
    }

    case VIDIOC_REQBUFS:
    case VIDIOC_STREAMON:
    case VIDIOC_STREAMOFF:
        return 0;

    case VIDIOC_QBUF: {
        struct v4l2_buffer *buf = arg;

        if (buf->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            conv_qbuf_out_count++;
            return 0;
        }
        if (buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
            conv_qbuf_cap_count++;
            conv_last_cap_fd = buf->m.planes[0].m.fd;
            conv_last_cap_index = buf->index;
            conv_dqbuf_ready = true;
            return 0;
        }
        errno = EINVAL;
        return -1;
    }

    case VIDIOC_DQBUF: {
        struct v4l2_buffer *buf = arg;

        if (!conv_dqbuf_ready) {
            errno = EAGAIN;
            return -1;
        }
        buf->index = conv_last_cap_index;
        buf->flags = 0;
        if (buf->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
            conv_dqbuf_ready = false;
        return 0;
    }

    default:
        errno = ENOTTY;
        return -1;
    }
}

int __wrap_ioctl(int fd, unsigned long request, ...)
{
    va_list ap;
    va_start(ap, request);
    void *arg = va_arg(ap, void *);
    va_end(ap);

    if (is_conv_fd(fd))
        return conv_ioctl(fd, request, arg);

    switch (request) {
    case VIDIOC_QUERYCAP: {
        struct v4l2_capability *cap = arg;

        memset(cap, 0, sizeof(*cap));
        snprintf((char *)cap->driver, sizeof(cap->driver), "mock-p010");
        cap->capabilities = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING |
                            V4L2_CAP_DEVICE_CAPS;
        cap->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
        return 0;
    }

    case VIDIOC_ENUM_FMT: {
        struct v4l2_fmtdesc *desc = arg;

        if (desc->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            if (desc->index == 0) {
                desc->pixelformat = V4L2_PIX_FMT_HEVC_SLICE;
                return 0;
            }
            errno = EINVAL;
            return -1;
        }
        if (desc->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
            /* Offer native P010 first, then NV12 (unless P010-only mode). */
            if (desc->index == 0) {
                desc->pixelformat = V4L2_PIX_FMT_P010;
                return 0;
            }
            if (!mock_decoder_p010_only && desc->index == 1) {
                desc->pixelformat = V4L2_PIX_FMT_NV12;
                return 0;
            }
            errno = EINVAL;
            return -1;
        }
        errno = EINVAL;
        return -1;
    }

    case VIDIOC_ENUM_FRAMESIZES: {
        struct v4l2_frmsizeenum *sz = arg;

        if (sz->index != 0) {
            errno = EINVAL;
            return -1;
        }
        sz->type = V4L2_FRMSIZE_TYPE_STEPWISE;
        sz->stepwise.min_width = 16;
        sz->stepwise.max_width = 4096;
        sz->stepwise.step_width = 16;
        sz->stepwise.min_height = 16;
        sz->stepwise.max_height = 4096;
        sz->stepwise.step_height = 16;
        return 0;
    }

    case VIDIOC_TRY_FMT:
    case VIDIOC_S_FMT: {
        struct v4l2_format *fmt = arg;

        if (fmt->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            if (fmt->fmt.pix_mp.pixelformat != V4L2_PIX_FMT_HEVC_SLICE) {
                errno = EINVAL;
                return -1;
            }
            fmt->fmt.pix_mp.num_planes = 1;
            if (!fmt->fmt.pix_mp.plane_fmt[0].sizeimage)
                fmt->fmt.pix_mp.plane_fmt[0].sizeimage = 1024 * 1024;
            if (request == VIDIOC_S_FMT)
                current_output_fmt = *fmt;
            return 0;
        }
        if (fmt->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
            uint32_t pf = fmt->fmt.pix_mp.pixelformat;

            if (pf != V4L2_PIX_FMT_P010 &&
                (mock_decoder_p010_only || pf != V4L2_PIX_FMT_NV12)) {
                errno = EINVAL;
                return -1;
            }
            fill_pix_mp(&fmt->fmt.pix_mp);
            if (request == VIDIOC_S_FMT)
                current_capture_fmt = *fmt;
            return 0;
        }
        errno = EINVAL;
        return -1;
    }

    case VIDIOC_G_FMT: {
        struct v4l2_format *fmt = arg;

        if (fmt->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            *fmt = current_output_fmt;
            return 0;
        }
        if (fmt->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
            *fmt = current_capture_fmt;
            return 0;
        }
        errno = EINVAL;
        return -1;
    }

    case VIDIOC_REQBUFS: {
        struct v4l2_requestbuffers *req = arg;

        req->capabilities = V4L2_BUF_CAP_SUPPORTS_MMAP |
                            V4L2_BUF_CAP_SUPPORTS_DMABUF |
                            V4L2_BUF_CAP_SUPPORTS_REQUESTS;
        return 0;
    }

    case VIDIOC_CREATE_BUFS: {
        struct v4l2_create_buffers *bufs = arg;

        if (bufs->count == 0) {
            bufs->capabilities = V4L2_BUF_CAP_SUPPORTS_MMAP |
                                 V4L2_BUF_CAP_SUPPORTS_DMABUF |
                                 V4L2_BUF_CAP_SUPPORTS_REQUESTS;
            return 0;
        }
        if (bufs->format.type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
            fill_pix_mp(&bufs->format.fmt.pix_mp);
            bufs->index = next_capture_index++;
        } else {
            bufs->index = 0;
        }
        return 0;
    }

    case VIDIOC_QUERYBUF: {
        struct v4l2_buffer *buf = arg;

        if (buf->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
            buf->length = 1;
            buf->m.planes[0].length =
                current_capture_fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
            buf->m.planes[0].m.mem_offset = 0;
            return 0;
        }
        if (buf->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
            buf->length = 1;
            buf->m.planes[0].length =
                current_output_fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
            buf->m.planes[0].m.mem_offset = 0;
            return 0;
        }
        errno = EINVAL;
        return -1;
    }

    case VIDIOC_EXPBUF: {
        struct v4l2_exportbuffer *exp = arg;
        int expfd = open("/dev/null", O_RDWR | O_CLOEXEC);

        if (expfd < 0)
            return -1;
        exp->fd = expfd;
        return 0;
    }

    case VIDIOC_QUERY_EXT_CTRL: {
        struct v4l2_query_ext_ctrl *q = arg;

        if (q->id == V4L2_CID_STATELESS_HEVC_DECODE_MODE) {
            q->default_value = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED;
            return 0;
        }
        if (q->id == V4L2_CID_STATELESS_HEVC_START_CODE) {
            q->default_value = V4L2_STATELESS_HEVC_START_CODE_NONE;
            return 0;
        }
        errno = EINVAL;
        return -1;
    }

    case MEDIA_IOC_REQUEST_ALLOC: {
        int reqfd = open("/dev/null", O_RDWR | O_CLOEXEC);

        if (reqfd < 0)
            return -1;
        *(int *)arg = reqfd;
        return 0;
    }

    case VIDIOC_S_EXT_CTRLS:
    case VIDIOC_G_EXT_CTRLS:
    case VIDIOC_STREAMON:
    case VIDIOC_STREAMOFF:
        return 0;

    case VIDIOC_DQBUF:
        errno = EAGAIN;
        return -1;

    default:
        errno = ENOTTY;
        return -1;
    }
}

static struct v4l2r_driver drv;
static struct VADriverContext va;
static char mock_video_path[64];

static void driver_setup(bool probe_converter_live)
{
    int tmpfd;

    memset(&drv, 0, sizeof(drv));
    assert(!pthread_mutex_init(&drv.mutex, NULL));
    assert(!pthread_mutex_init(&drv.api_mutex, NULL));
    assert(!v4l2r_handles_init(&drv.configs, V4L2R_ID_OFFSET_CONFIG));
    assert(!v4l2r_handles_init(&drv.contexts, V4L2R_ID_OFFSET_CONTEXT));
    assert(!v4l2r_handles_init(&drv.surfaces, V4L2R_ID_OFFSET_SURFACE));
    assert(!v4l2r_handles_init(&drv.buffers, V4L2R_ID_OFFSET_BUFFER));
    assert(!v4l2r_handles_init(&drv.images, V4L2R_ID_OFFSET_IMAGE));

    snprintf(mock_video_path, sizeof(mock_video_path),
             "/tmp/v4l2r-main10-rt-XXXXXX");
    tmpfd = mkstemp(mock_video_path);
    assert(tmpfd >= 0);
    assert(ftruncate(tmpfd, 2 * 1024 * 1024) == 0);
    assert(!close(tmpfd));

    drv.nb_decoders = 1;
    snprintf(drv.decoders[0].video_path, sizeof(drv.decoders[0].video_path),
             "%s", mock_video_path);
    snprintf(drv.decoders[0].media_path, sizeof(drv.decoders[0].media_path),
             "/dev/null");
    drv.decoders[0].pixelformats[0] = V4L2_PIX_FMT_HEVC_SLICE;
    drv.decoders[0].nb_pixelformats = 1;
    drv.decoders[0].hevc_10bit = true;
    drv.converter_probed = !probe_converter_live;
    drv.encoders_probed = true;
    drv.p010_probed = true;
    drv.p010_native = true;

    memset(&va, 0, sizeof(va));
    va.pDriverData = &drv;
}

static void driver_teardown(void)
{
    v4l2r_handles_destroy(&drv.images);
    v4l2r_handles_destroy(&drv.buffers);
    v4l2r_handles_destroy(&drv.surfaces);
    v4l2r_handles_destroy(&drv.contexts);
    v4l2r_handles_destroy(&drv.configs);
    pthread_mutex_destroy(&drv.api_mutex);
    pthread_mutex_destroy(&drv.mutex);
    if (mock_video_path[0]) {
        unlink(mock_video_path);
        mock_video_path[0] = 0;
    }
}

static void run_case(unsigned int config_rt, unsigned int surface_rt,
                     bool pre_export, uint32_t expected_capture_pf,
                     uint32_t expected_drm_fourcc)
{
    VAConfigAttrib attrib = {
        .type = VAConfigAttribRTFormat,
        .value = config_rt,
    };
    VAConfigID cfg = VA_INVALID_ID;
    VAContextID cid = VA_INVALID_ID;
    VASurfaceID sid = VA_INVALID_ID;
    struct v4l2r_context *ctx;
    struct v4l2r_surface *surface;

    mock_decoder_p010_only = false;
    mock_converter_enabled = false;
    mock_converter_extra_nv16 = false;
    mock_primary_converter_enabled = false;
    reset_mock_device();
    driver_setup(false);

    assert(v4l2r_CreateConfig(&va, VAProfileHEVCMain10, VAEntrypointVLD,
                              config_rt ? &attrib : NULL,
                              config_rt ? 1 : 0, &cfg) == VA_STATUS_SUCCESS);
    assert(v4l2r_CreateSurfaces2(&va, surface_rt, 64, 64, &sid, 1,
                                 NULL, 0) == VA_STATUS_SUCCESS);
    surface = V4L2R_SURFACE(&drv, sid);
    assert(surface);

    if (pre_export) {
        VADRMPRIMESurfaceDescriptor desc;

        assert(v4l2r_ExportSurfaceHandle(&va, sid,
                                         VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2,
                                         VA_EXPORT_SURFACE_READ_ONLY |
                                         VA_EXPORT_SURFACE_SEPARATE_LAYERS,
                                         &desc) == VA_STATUS_SUCCESS);
        assert(desc.fourcc == expected_drm_fourcc);
        for (uint32_t i = 0; i < desc.num_objects; i++)
            assert(!close(desc.objects[i].fd));
        assert(surface->backing);
        assert(surface->backing->pixelformat == expected_capture_pf);
    }

    assert(v4l2r_CreateContext(&va, cfg, 64, 64, VA_PROGRESSIVE,
                               &sid, 1, &cid) == VA_STATUS_SUCCESS);
    ctx = V4L2R_CONTEXT(&drv, cid);
    assert(ctx);

    assert(v4l2r_context_bind_surface(ctx, surface) == VA_STATUS_SUCCESS);
    assert(!ctx->failed);
    assert(ctx->streaming);
    assert(!ctx->conv);
    assert(v4l2r_format_pixelformat(&ctx->capture_format) ==
           expected_capture_pf);
    assert(ctx->capture_memory ==
           (pre_export ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP));

    assert(v4l2r_DestroyContext(&va, cid) == VA_STATUS_SUCCESS);
    assert(v4l2r_DestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    assert(v4l2r_DestroyConfig(&va, cfg) == VA_STATUS_SUCCESS);
    driver_teardown();
}

/* Scenario 1: P010-only decoder + P010->NV12-only converter (no other
 * non-VA-fourcc input) discovers the converter and converts in place into
 * a compatible client-owned linear NV12 PRIME2 surface. */
static void run_p010_only_converter_case(void)
{
    VAConfigAttrib attrib = {
        .type = VAConfigAttribRTFormat,
        .value = VA_RT_FORMAT_YUV420,
    };
    VAConfigID cfg = VA_INVALID_ID;
    VAContextID cid = VA_INVALID_ID;
    VASurfaceID sid = VA_INVALID_ID;
    struct v4l2r_context *ctx;
    struct v4l2r_surface *surface;
    struct v4l2r_surface_backing *orig_backing;
    int obj_fd;
    int orig_fd;
    VADRMPRIMESurfaceDescriptor desc;
    VASurfaceAttrib sattrs[2];

    mock_decoder_p010_only = true;
    mock_converter_enabled = true;
    mock_converter_extra_nv16 = false;
    reset_mock_device();
    driver_setup(true);

    /* Discovery must accept a converter whose only input is P010. */
    assert(v4l2r_converter_available(&drv));
    assert(v4l2r_converter_supports(&drv, V4L2_PIX_FMT_P010));

    obj_fd = open("/dev/null", O_RDWR | O_CLOEXEC);
    assert(obj_fd >= 0);

    memset(&desc, 0, sizeof(desc));
    desc.fourcc = VA_FOURCC_NV12;
    desc.width = 64;
    desc.height = 64;
    desc.num_objects = 1;
    desc.objects[0].fd = obj_fd;
    desc.objects[0].size = 64 * 64 * 3 / 2;
    desc.objects[0].drm_format_modifier = DRM_FORMAT_MOD_LINEAR;
    desc.num_layers = 1;
    desc.layers[0].drm_format = DRM_FORMAT_NV12;
    desc.layers[0].num_planes = 2;
    desc.layers[0].object_index[0] = 0;
    desc.layers[0].offset[0] = 0;
    desc.layers[0].pitch[0] = 64;
    desc.layers[0].object_index[1] = 0;
    desc.layers[0].offset[1] = 64 * 64;
    desc.layers[0].pitch[1] = 64;

    memset(sattrs, 0, sizeof(sattrs));
    sattrs[0].type = VASurfaceAttribMemoryType;
    sattrs[0].flags = VA_SURFACE_ATTRIB_SETTABLE;
    sattrs[0].value.type = VAGenericValueTypeInteger;
    sattrs[0].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2;
    sattrs[1].type = VASurfaceAttribExternalBufferDescriptor;
    sattrs[1].flags = VA_SURFACE_ATTRIB_SETTABLE;
    sattrs[1].value.type = VAGenericValueTypePointer;
    sattrs[1].value.value.p = &desc;

    assert(v4l2r_CreateConfig(&va, VAProfileHEVCMain10, VAEntrypointVLD,
                              &attrib, 1, &cfg) == VA_STATUS_SUCCESS);
    assert(v4l2r_CreateSurfaces2(&va, VA_RT_FORMAT_YUV420, 64, 64, &sid, 1,
                                 sattrs, 2) == VA_STATUS_SUCCESS);
    assert(!close(obj_fd));

    surface = V4L2R_SURFACE(&drv, sid);
    assert(surface && surface->backing);
    orig_backing = surface->backing;
    orig_fd = orig_backing->dmabuf_fd[0];

    assert(v4l2r_CreateContext(&va, cfg, 64, 64, VA_PROGRESSIVE,
                               &sid, 1, &cid) == VA_STATUS_SUCCESS);
    ctx = V4L2R_CONTEXT(&drv, cid);
    assert(ctx);

    assert(v4l2r_context_bind_surface(ctx, surface) == VA_STATUS_SUCCESS);
    assert(!ctx->failed);
    assert(ctx->streaming);
    assert(ctx->conv != NULL);
    assert(v4l2r_format_pixelformat(&ctx->capture_format) == V4L2_PIX_FMT_P010);
    assert(v4l2r_format_pixelformat(&ctx->conv->capture_format) ==
           V4L2_PIX_FMT_NV12);
    assert(ctx->capture_memory == V4L2_MEMORY_MMAP);
    assert(surface->backing == orig_backing);
    assert(surface->backing->dmabuf_fd[0] == orig_fd);

    /* Kick conversion and verify it targets the original client-owned fd. */
    v4l2r_convert_kick(ctx, surface->capture_index);
    assert(surface->convert_pending);
    assert(conv_qbuf_out_count == 1);
    assert(conv_qbuf_cap_count == 1);
    assert(conv_last_cap_fd == orig_fd);
    assert(surface->backing == orig_backing);

    assert(v4l2r_convert_wait(surface) == VA_STATUS_SUCCESS);
    assert(!surface->convert_pending);
    assert(surface->decode_status == VA_STATUS_SUCCESS);

    assert(v4l2r_DestroyContext(&va, cid) == VA_STATUS_SUCCESS);
    assert(v4l2r_DestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    assert(v4l2r_DestroyConfig(&va, cfg) == VA_STATUS_SUCCESS);
    driver_teardown();
}

/* Scenario 2: Linear 64x64 PRIME2 NV12 import with 2 separate objects
 * (Y=4096, UV=2048, pitch 64) on a P010-only decoder with a single-plane
 * NV12 converter must fail cleanly without freeing or replacing the
 * client-owned backing. */
static void run_incompatible_prime2_converter_case(void)
{
    VAConfigAttrib attrib = {
        .type = VAConfigAttribRTFormat,
        .value = VA_RT_FORMAT_YUV420,
    };
    VAConfigID cfg = VA_INVALID_ID;
    VAContextID cid = VA_INVALID_ID;
    VASurfaceID sid = VA_INVALID_ID;
    struct v4l2r_context *ctx;
    struct v4l2r_surface *surface;
    struct v4l2r_surface_backing *orig_backing;
    int fd_y, fd_uv;
    int orig_fd0, orig_fd1;
    VADRMPRIMESurfaceDescriptor desc;
    VASurfaceAttrib sattrs[2];

    mock_decoder_p010_only = true;
    mock_converter_enabled = true;
    mock_converter_extra_nv16 = true;
    reset_mock_device();
    driver_setup(true);

    assert(v4l2r_converter_available(&drv));
    assert(v4l2r_converter_supports(&drv, V4L2_PIX_FMT_P010));

    fd_y = open("/dev/null", O_RDWR | O_CLOEXEC);
    fd_uv = open("/dev/null", O_RDWR | O_CLOEXEC);
    assert(fd_y >= 0 && fd_uv >= 0);

    memset(&desc, 0, sizeof(desc));
    desc.fourcc = VA_FOURCC_NV12;
    desc.width = 64;
    desc.height = 64;
    desc.num_objects = 2;
    desc.objects[0].fd = fd_y;
    desc.objects[0].size = 4096;
    desc.objects[0].drm_format_modifier = DRM_FORMAT_MOD_LINEAR;
    desc.objects[1].fd = fd_uv;
    desc.objects[1].size = 2048;
    desc.objects[1].drm_format_modifier = DRM_FORMAT_MOD_LINEAR;
    desc.num_layers = 2;
    desc.layers[0].drm_format = DRM_FORMAT_R8;
    desc.layers[0].num_planes = 1;
    desc.layers[0].object_index[0] = 0;
    desc.layers[0].offset[0] = 0;
    desc.layers[0].pitch[0] = 64;
    desc.layers[1].drm_format = DRM_FORMAT_GR88;
    desc.layers[1].num_planes = 1;
    desc.layers[1].object_index[0] = 1;
    desc.layers[1].offset[0] = 0;
    desc.layers[1].pitch[0] = 64;

    memset(sattrs, 0, sizeof(sattrs));
    sattrs[0].type = VASurfaceAttribMemoryType;
    sattrs[0].flags = VA_SURFACE_ATTRIB_SETTABLE;
    sattrs[0].value.type = VAGenericValueTypeInteger;
    sattrs[0].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2;
    sattrs[1].type = VASurfaceAttribExternalBufferDescriptor;
    sattrs[1].flags = VA_SURFACE_ATTRIB_SETTABLE;
    sattrs[1].value.type = VAGenericValueTypePointer;
    sattrs[1].value.value.p = &desc;

    assert(v4l2r_CreateConfig(&va, VAProfileHEVCMain10, VAEntrypointVLD,
                              &attrib, 1, &cfg) == VA_STATUS_SUCCESS);
    assert(v4l2r_CreateSurfaces2(&va, VA_RT_FORMAT_YUV420, 64, 64, &sid, 1,
                                 sattrs, 2) == VA_STATUS_SUCCESS);
    assert(!close(fd_y));
    assert(!close(fd_uv));

    surface = V4L2R_SURFACE(&drv, sid);
    assert(surface && surface->backing);
    orig_backing = surface->backing;
    assert(orig_backing->imported);
    assert(orig_backing->nb_planes == 2);
    orig_fd0 = orig_backing->dmabuf_fd[0];
    orig_fd1 = orig_backing->dmabuf_fd[1];

    assert(v4l2r_CreateContext(&va, cfg, 64, 64, VA_PROGRESSIVE,
                               &sid, 1, &cid) == VA_STATUS_SUCCESS);
    ctx = V4L2R_CONTEXT(&drv, cid);
    assert(ctx);

    /* Bind must refuse the incompatible 2-object layout instead of replacing it. */
    assert(v4l2r_context_bind_surface(ctx, surface) ==
           VA_STATUS_ERROR_OPERATION_FAILED);
    assert(ctx->failed);
    assert(ctx->conv != NULL);
    assert(conv_qbuf_out_count == 0);
    assert(conv_qbuf_cap_count == 0);
    assert(surface->backing == orig_backing);
    assert(surface->backing->nb_planes == 2);
    assert(surface->backing->dmabuf_fd[0] == orig_fd0);
    assert(surface->backing->dmabuf_fd[1] == orig_fd1);

    /* Direct v4l2r_surface_convert_backing() must also refuse and preserve it. */
    surface->ctx = ctx;
    assert(v4l2r_surface_convert_backing(&drv, surface) ==
           VA_STATUS_ERROR_OPERATION_FAILED);
    surface->ctx = NULL;
    assert(surface->backing == orig_backing);
    assert(surface->backing->nb_planes == 2);
    assert(surface->backing->dmabuf_fd[0] == orig_fd0);
    assert(surface->backing->dmabuf_fd[1] == orig_fd1);

    assert(v4l2r_DestroyContext(&va, cid) == VA_STATUS_SUCCESS);
    assert(v4l2r_DestroySurfaces(&va, &sid, 1) == VA_STATUS_SUCCESS);
    assert(v4l2r_DestroyConfig(&va, cfg) == VA_STATUS_SUCCESS);
    driver_teardown();
}

static void run_converter_preference_case(void)
{
    reset_mock_device();
    mock_converter_extra_nv16 = false;
    mock_converter_enabled = true;
    mock_primary_converter_enabled = true;
    driver_setup(true);

    /* /dev/video1 is P010-only while /dev/video2 supports NV15 + P010.
     * Discovery must keep scanning past the P010-only fallback and pick
     * /dev/video2 so non-VA-fourcc formats (NV15) are not shadowed. */
    assert(v4l2r_converter_available(&drv));
    assert(strcmp(drv.converter.video_path, MOCK_PRIMARY_CONVERTER_PATH) == 0);
    assert(v4l2r_converter_supports(&drv, V4L2_PIX_FMT_NV16));
    assert(v4l2r_converter_supports(&drv, V4L2_PIX_FMT_P010));

    driver_teardown();
}

int main(void)
{
    struct rlimit core = { 0, 0 };

    assert(!setrlimit(RLIMIT_CORE, &core));

    /* Main10 + VA_RT_FORMAT_YUV420 + pre-exported 8-bit NV12 surface:
     * must negotiate NV12 and bind in DMABUF mode without failing. */
    run_case(VA_RT_FORMAT_YUV420, VA_RT_FORMAT_YUV420, true,
             V4L2_PIX_FMT_NV12, DRM_FORMAT_NV12);

    /* Main10 + VA_RT_FORMAT_YUV420_10 + 10-bit P010 surface (pre-exported
     * DMABUF and default MMAP): must keep the direct native P010 path. */
    run_case(VA_RT_FORMAT_YUV420_10, VA_RT_FORMAT_YUV420_10, true,
             V4L2_PIX_FMT_P010, DRM_FORMAT_P010);
    run_case(VA_RT_FORMAT_YUV420_10, VA_RT_FORMAT_YUV420_10, false,
             V4L2_PIX_FMT_P010, DRM_FORMAT_P010);

    /* Main10 with omitted RT format + pre-exported 8-bit NV12 surface:
     * must honor the exported NV12 backing rather than forcing P010. */
    run_case(0, VA_RT_FORMAT_YUV420, true,
             V4L2_PIX_FMT_NV12, DRM_FORMAT_NV12);

    /* P010-only decoder + P010->NV12-only converter discovery & conversion. */
    run_p010_only_converter_case();

    /* Incompatible 2-object PRIME2 NV12 import must fail cleanly without
     * replacing the client-owned backing. */
    run_incompatible_prime2_converter_case();

    /* Prefer non-VA-fourcc converter over earlier P010-only fallback. */
    run_converter_preference_case();

    return 0;
}

#else
int main(void)
{
    return 77;
}
#endif
