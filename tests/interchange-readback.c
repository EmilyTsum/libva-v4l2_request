/* Offline unit test for v4l2r_converter_readback() / release():
 * covers the AX12 -> NV12 success path (mapped pointer + exported dma-buf)
 * and error cleanup on EXPBUF failure and DQBUF error flag. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include "v4l2_request.h"

#define TEST_W 128u
#define TEST_H 64u
#define AX12_OBJ_SIZE 16384u
#define NV12_SIZE (TEST_W * TEST_H * 3u / 2u)
#define MOCK_CONV_FD 900
#define MOCK_EXPBUF_FD 901
#define MOCK_SRC_FD 902

static int open_calls;
static int close_conv_calls;
static int close_expbuf_calls;
static int mmap_calls;
static int munmap_calls;
static bool fail_expbuf;
static bool fail_dqbuf_error;
static uint8_t mock_buf[NV12_SIZE];

int __wrap_open(const char *path, int flags, ...)
{
	(void)flags;
	if (path && strcmp(path, "/dev/video-mock-conv") == 0) {
		open_calls++;
		return MOCK_CONV_FD;
	}
	errno = ENOENT;
	return -1;
}

int __wrap_open64(const char *path, int flags, ...)
{
	return __wrap_open(path, flags);
}

int __wrap_close(int fd)
{
	if (fd == MOCK_CONV_FD) {
		close_conv_calls++;
		return 0;
	}
	if (fd == MOCK_EXPBUF_FD) {
		close_expbuf_calls++;
		return 0;
	}
	errno = EBADF;
	return -1;
}

void *__wrap_mmap(void *addr, size_t length, int prot, int flags, int fd,
		  off_t offset)
{
	(void)addr;
	(void)prot;
	(void)flags;
	(void)offset;
	if (fd == MOCK_CONV_FD && length == NV12_SIZE) {
		mmap_calls++;
		return mock_buf;
	}
	errno = EINVAL;
	return MAP_FAILED;
}

void *__wrap_mmap64(void *addr, size_t length, int prot, int flags, int fd,
		    off_t offset)
{
	return __wrap_mmap(addr, length, prot, flags, fd, offset);
}

int __wrap_munmap(void *addr, size_t length)
{
	if (addr == mock_buf && length == NV12_SIZE) {
		munmap_calls++;
		return 0;
	}
	errno = EINVAL;
	return -1;
}

int __wrap_ioctl(int fd, unsigned long request, ...)
{
	va_list ap;
	void *arg;

	if (fd != MOCK_CONV_FD) {
		errno = EBADF;
		return -1;
	}

	va_start(ap, request);
	arg = va_arg(ap, void *);
	va_end(ap);

	switch (request) {
	case VIDIOC_S_FMT: {
		struct v4l2_format *fmt = arg;

		if (V4L2_TYPE_IS_OUTPUT(fmt->type)) {
			fmt->fmt.pix_mp.num_planes = 1;
			fmt->fmt.pix_mp.plane_fmt[0].bytesperline = TEST_W;
			fmt->fmt.pix_mp.plane_fmt[0].sizeimage = AX12_OBJ_SIZE;
		} else {
			fmt->fmt.pix_mp.num_planes = 1;
			fmt->fmt.pix_mp.plane_fmt[0].bytesperline = TEST_W;
			fmt->fmt.pix_mp.plane_fmt[0].sizeimage = NV12_SIZE;
		}
		return 0;
	}
	case VIDIOC_REQBUFS:
		return 0;
	case VIDIOC_QUERYBUF: {
		struct v4l2_buffer *buf = arg;

		buf->m.planes[0].length = NV12_SIZE;
		buf->m.planes[0].m.mem_offset = 0;
		return 0;
	}
	case VIDIOC_EXPBUF: {
		struct v4l2_exportbuffer *eb = arg;

		if (fail_expbuf) {
			errno = ENOTSUP;
			return -1;
		}
		eb->fd = MOCK_EXPBUF_FD;
		return 0;
	}
	case VIDIOC_STREAMON:
	case VIDIOC_QBUF:
		return 0;
	case VIDIOC_DQBUF: {
		struct v4l2_buffer *buf = arg;

		buf->index = 0;
		buf->flags = fail_dqbuf_error ? V4L2_BUF_FLAG_ERROR : 0;
		buf->m.planes[0].bytesused = NV12_SIZE;
		return 0;
	}
	default:
		errno = ENOTTY;
		return -1;
	}
}

static void reset_state(void)
{
	open_calls = 0;
	close_conv_calls = 0;
	close_expbuf_calls = 0;
	mmap_calls = 0;
	munmap_calls = 0;
	fail_expbuf = false;
	fail_dqbuf_error = false;
	memset(mock_buf, 0x5a, sizeof(mock_buf));
}

static void init_driver(struct v4l2r_driver *drv)
{
	memset(drv, 0, sizeof(*drv));
	drv->converter_probed = true;
	drv->has_converter = true;
	snprintf(drv->converter.video_path, sizeof(drv->converter.video_path),
		 "/dev/video-mock-conv");
	drv->converter.pixelformats[0] = V4L2_PIX_FMT_APPLE_AX12;
	drv->converter.nb_pixelformats = 1;
	drv->converter.capture_pixelformats[0] = V4L2_PIX_FMT_NV12;
	drv->converter.nb_capture_pixelformats = 1;
}

static void init_src_view(struct v4l2r_frame_view *src)
{
	memset(src, 0, sizeof(*src));
	src->info = v4l2r_format_by_pixelformat(V4L2_PIX_FMT_APPLE_AX12);
	assert(src->info != NULL);
	src->pixelformat = V4L2_PIX_FMT_APPLE_AX12;
	src->width = TEST_W;
	src->height = TEST_H;
	src->pitch = TEST_W;
	src->drm_modifier = src->info->drm_modifier;
	src->nb_planes = 1;
	src->plane_size[0] = AX12_OBJ_SIZE;
	src->dmabuf_fd[0] = MOCK_SRC_FD;
}

static void test_success(void)
{
	struct v4l2r_driver drv;
	struct v4l2r_frame_view src, dst;
	struct v4l2r_readback rb = V4L2R_READBACK_INIT;

	reset_state();
	init_driver(&drv);
	init_src_view(&src);

	assert(v4l2r_converter_readback(&drv, &src, &dst, &rb) ==
	       VA_STATUS_SUCCESS);
	assert(dst.pixelformat == V4L2_PIX_FMT_NV12);
	assert(dst.width == TEST_W && dst.height == TEST_H);
	assert(dst.pitch == TEST_W);
	assert(dst.map[0] == mock_buf);
	assert(dst.dmabuf_fd[0] == MOCK_EXPBUF_FD);
	assert(dst.plane_size[0] == NV12_SIZE);
	assert(rb.fd == MOCK_CONV_FD && rb.dmabuf == MOCK_EXPBUF_FD);

	v4l2r_converter_readback_release(&rb);
	assert(rb.fd == -1 && rb.dmabuf == -1 && rb.map == NULL);
	assert(rb.length == 0);
	assert(open_calls == 1 && close_conv_calls == 1);
	assert(close_expbuf_calls == 1);
	assert(mmap_calls == 1 && munmap_calls == 1);
}

static void test_expbuf_failure_cleanup(void)
{
	struct v4l2r_driver drv;
	struct v4l2r_frame_view src, dst;
	struct v4l2r_readback rb = V4L2R_READBACK_INIT;

	reset_state();
	fail_expbuf = true;
	init_driver(&drv);
	init_src_view(&src);

	assert(v4l2r_converter_readback(&drv, &src, &dst, &rb) ==
	       VA_STATUS_ERROR_OPERATION_FAILED);
	assert(rb.fd == -1 && rb.dmabuf == -1 && rb.map == NULL);
	assert(open_calls == 1 && close_conv_calls == 1);
	assert(close_expbuf_calls == 0);
	assert(mmap_calls == 1 && munmap_calls == 1);
}

static void test_dqbuf_error_cleanup(void)
{
	struct v4l2r_driver drv;
	struct v4l2r_frame_view src, dst;
	struct v4l2r_readback rb = V4L2R_READBACK_INIT;

	reset_state();
	fail_dqbuf_error = true;
	init_driver(&drv);
	init_src_view(&src);

	assert(v4l2r_converter_readback(&drv, &src, &dst, &rb) ==
	       VA_STATUS_ERROR_OPERATION_FAILED);
	assert(rb.fd == -1 && rb.dmabuf == -1 && rb.map == NULL);
	assert(open_calls == 1 && close_conv_calls == 1);
	assert(close_expbuf_calls == 1);
	assert(mmap_calls == 1 && munmap_calls == 1);
}

int main(void)
{
	test_success();
	test_expbuf_failure_cleanup();
	test_dqbuf_error_cleanup();
	printf("interchange-readback: ok\n");
	return 0;
}
