/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * A request-capable M2M node is a decoder only when it reads a coded format
 * some codec handles: a converter that takes requests (the Apple scaler's AV1
 * film grain) must stay a converter. Fake ioctls, no hardware.
 */
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include "v4l2_request.h"

static const uint32_t *output_formats;
static unsigned int nb_output_formats;

int __wrap_ioctl(int fd, unsigned long request, ...)
{
    (void)fd;
    va_list ap;
    va_start(ap, request);
    void *arg = va_arg(ap, void *);
    va_end(ap);

    if (request == VIDIOC_QUERYCAP) {
        struct v4l2_capability *cap = arg;
        cap->capabilities = V4L2_CAP_DEVICE_CAPS | V4L2_CAP_VIDEO_M2M_MPLANE |
                            V4L2_CAP_STREAMING;
        cap->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
        snprintf((char *)cap->card, sizeof(cap->card), "model");
        return 0;
    }
    if (request == VIDIOC_CREATE_BUFS) {
        ((struct v4l2_create_buffers *)arg)->capabilities =
            V4L2_BUF_CAP_SUPPORTS_MMAP | V4L2_BUF_CAP_SUPPORTS_REQUESTS;
        return 0;
    }
    if (request == VIDIOC_ENUM_FMT) {
        struct v4l2_fmtdesc *fmtdesc = arg;
        assert(fmtdesc->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
        if (fmtdesc->index >= nb_output_formats) {
            errno = EINVAL;
            return -1;
        }
        fmtdesc->pixelformat = output_formats[fmtdesc->index];
        return 0;
    }
    /* the H.264/HEVC 10-bit probes: not this test's concern */
    errno = EINVAL;
    return -1;
}

static bool probe(const uint32_t *formats, unsigned int count)
{
    struct v4l2r_decoder decoder = {0};

    output_formats = formats;
    nb_output_formats = count;
    return v4l2r_video_device_is_request_decoder("/dev/null", &decoder);
}

int main(void)
{
    unsigned int nb_codecs;
    const struct v4l2r_codec **codecs = v4l2r_codec_list(&nb_codecs);
    const uint32_t converter[] = { V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV12M };

    assert(!probe(converter, 2));
    assert(!probe(NULL, 0));
    if (nb_codecs) {
        const uint32_t decoder[] = { V4L2_PIX_FMT_NV12, codecs[0]->pixelformat };

        assert(probe(decoder, 2));
    }
    printf("request-decoder-probe: ok (%u codecs)\n", nb_codecs);
    return 0;
}
