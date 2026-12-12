/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Main10 RT-format negotiation and pre-decode export on a native-P010 mock
 * decoder. Verifies that:
 *  1. A Main10 config created with VA_RT_FORMAT_YUV420 and an 8-bit NV12
 *     surface exported before first decode negotiates NV12 on CAPTURE and
 *     binds in DMABUF mode without failing the context.
 *  2. A Main10 config created with VA_RT_FORMAT_YUV420_10 and a 10-bit P010
 *     surface (both pre-exported DMABUF and default MMAP) keeps the direct
 *     native P010 CAPTURE path.
 *  3. A Main10 config created with no explicit RT format (YUV420 | YUV420_10)
 *     honors a pre-exported 8-bit NV12 surface backing and negotiates NV12. */
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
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

static struct v4l2_format current_output_fmt;
static struct v4l2_format current_capture_fmt;
static uint32_t next_capture_index;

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

    next_capture_index = 0;
}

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
            /* Offer native P010 first, then NV12. */
            if (desc->index == 0) {
                desc->pixelformat = V4L2_PIX_FMT_P010;
                return 0;
            }
            if (desc->index == 1) {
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

            if (pf != V4L2_PIX_FMT_NV12 && pf != V4L2_PIX_FMT_P010) {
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

static void driver_setup(void)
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
    drv.converter_probed = true;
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
        mock_video_path[0] = '\0';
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

    reset_mock_device();
    driver_setup();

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

    return 0;
}

#else
int main(void)
{
    return 77;
}
#endif
