/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Offline unit test suite for VAEntrypointEncSlice (H.264 + HEVC 8/10-bit)
 * backed by a stateful V4L2 M2M mock modeling Apple AVE (ave0 + ave1).
 */
#define _GNU_SOURCE
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <unistd.h>

#include <linux/videodev2.h>
#include <linux/v4l2-controls.h>
#include <drm_fourcc.h>

#include "v4l2_request.h"

#include <va/va_drmcommon.h>
#include <va/va_enc_h264.h>
#include <va/va_enc_hevc.h>

#ifndef V4L2_CID_APPLE_AVE_PRIORITIZE_SPEED
#define V4L2_CID_APPLE_AVE_PRIORITIZE_SPEED (V4L2_CTRL_CLASS_CODEC | 0x1200)
#endif

#define FD_BASE		2000
#define MAX_FDS		512
#define MAX_BUFS	16
#define MAX_MAPS	512
#define MAX_DMABUFS	128
#define AVE_STRIDE_ALIGN 64u
#define AVE_MIN_OUT_BUFS 8u
#define AVE_CAP_SIZE	(256u * 1024u)

#define ALIGN_UP(x, a) (((x) + ((a) - 1u)) & ~((a) - 1u))

/* Real libc functions via --wrap */
int __real_open(const char *path, int flags, ...);
int __real_open64(const char *path, int flags, ...);
int __real___open_2(const char *path, int flags);
int __real___open64_2(const char *path, int flags);
int __real_close(int fd);
int __real_dup(int fd);
int __real_fcntl(int fd, int cmd, ...);
int __real_fcntl64(int fd, int cmd, ...);
off_t __real_lseek(int fd, off_t offset, int whence);
off64_t __real_lseek64(int fd, off64_t offset, int whence);
int __real_ioctl(int fd, unsigned long req, ...);
int __real_poll(struct pollfd *fds, nfds_t nfds, int timeout);
int __real___poll_chk(struct pollfd *fds, nfds_t nfds, int timeout, size_t len);
void *__real_mmap(void *addr, size_t len, int prot, int flags, int fd, off_t off);
void *__real_mmap64(void *addr, size_t len, int prot, int flags, int fd, off_t off);
int __real_munmap(void *addr, size_t len);
int __real_access(const char *path, int mode);
int __real_clock_gettime(clockid_t clk, struct timespec *ts);

/* --- Mock Apple AVE kernel state --- */

struct mock_dmabuf {
	bool used;
	unsigned int refs;
	uint8_t *data;
	size_t size;
};

struct mock_buf {
	uint8_t *data;
	size_t size;
	size_t plane_size[2];
	uint32_t offset;
	uint32_t bytesused;
	uint32_t data_offset;
	uint32_t flags;
	bool queued;
	bool ready;
};

enum mock_fd_kind {
	MOCK_FD_NONE = 0,
	MOCK_FD_AVE,
	MOCK_FD_AVE_SMALL,
	MOCK_FD_MCTF,
	MOCK_FD_DMABUF,
};

struct mock_fd {
	bool live;
	enum mock_fd_kind kind;
	int engine;		/* 0 = ave0, 1 = ave1, 2 = small */
	int dmabuf_idx;		/* for MOCK_FD_DMABUF */
	off_t dmabuf_pos;	/* for lseek() */

	struct v4l2_format out_fmt;
	struct v4l2_format cap_fmt;
	enum v4l2_memory out_mem;
	bool out_streaming;
	bool cap_streaming;
	bool session_active;

	struct mock_buf out_bufs[MAX_BUFS];
	unsigned int nb_out_bufs;
	struct mock_buf cap_bufs[MAX_BUFS];
	unsigned int nb_cap_bufs;
	int pending_cap_idx;

	/* Controls matching ave-v4l2.c defaults */
	int32_t b_frames;
	int32_t header_mode;
	int32_t gop_size;
	unsigned int bitrate_writes;
	int32_t bitrate_mode;
	int32_t bitrate;
	int32_t bitrate_peak;
	int32_t constant_quality;
	int32_t h264_profile;
	int32_t h264_level;
	int32_t h264_min_qp;
	int32_t h264_max_qp;
	int32_t hevc_profile;
	int32_t hevc_level;
	int32_t hevc_min_qp;
	int32_t hevc_max_qp;
	int32_t prioritize_speed;
	bool force_keyframe_next;
	unsigned int force_keyframe_count;
	uint32_t fps_num;
	uint32_t fps_den;
	uint32_t frame_seq;
};

struct mock_map {
	void *ptr;
	size_t len;
};

static pthread_mutex_t mock_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t mock_cond = PTHREAD_COND_INITIALIZER;

static struct mock_fd mock_fds[MAX_FDS];
static struct mock_dmabuf mock_dmabufs[MAX_DMABUFS];
static struct mock_map mock_maps[MAX_MAPS];

/* Observed stats & fault injection */
static unsigned int engine_sessions[3];
static unsigned int engine_limit[3];
static bool open_fail_engine[3];
static int last_engine_used;
/* OUTPUT frames queued and not yet dequeued, over all engines. */
static unsigned int frames_in_flight;
static enum v4l2_memory last_output_memory;
static uint32_t last_dmabuf_data_offset;
static uint32_t last_output_stride;
static uint32_t last_output_width;
static uint32_t last_output_height;
static uint32_t last_output_pixfmt;
static uint32_t last_output_num_planes;
static uint32_t last_dmabuf_plane_offset[2];
static bool last_dmabuf_plane_fd_distinct;
static uint32_t last_capture_pixfmt;
static struct mock_fd last_ctrl_snapshot;
static bool mock_advertise_mplane;
static int inject_qbuf_errno;
static bool inject_cap_error_flag;
static bool inject_poll_timeout;
static bool inject_bframes_reject;
static int inject_bitrate_errno;
static bool inject_bitrate_persist;
static bool inject_filler;
static bool inject_sfmt_clamp_height;
static bool inject_force_keyframe_eopnotsupp;
static int32_t inject_gop_size_clamp;
static bool fast_clock;
static uint64_t mock_clock_ns;

/* Synchronized pause/barrier hook inside poll() for concurrency/UAF tests. */
static bool poll_hold_engine[3];
static unsigned int poll_waiting_count;
static unsigned int poll_barrier_target;
static unsigned int poll_barrier_arrived;
static unsigned int poll_max_concurrent;

static void mock_reset(void)
{
	pthread_mutex_lock(&mock_lock);
	for (unsigned int i = 0; i < MAX_FDS; i++) {
		for (unsigned int b = 0; b < MAX_BUFS; b++) {
			free(mock_fds[i].out_bufs[b].data);
			free(mock_fds[i].cap_bufs[b].data);
		}
	}
	memset(mock_fds, 0, sizeof(mock_fds));
	for (unsigned int i = 0; i < MAX_DMABUFS; i++)
		free(mock_dmabufs[i].data);
	memset(mock_dmabufs, 0, sizeof(mock_dmabufs));
	memset(mock_maps, 0, sizeof(mock_maps));

	for (int i = 0; i < 3; i++) {
		engine_sessions[i] = 0;
		engine_limit[i] = 2;
		open_fail_engine[i] = false;
		poll_hold_engine[i] = false;
	}
	last_engine_used = -1;
	frames_in_flight = 0;
	last_output_memory = 0;
	last_dmabuf_data_offset = 0;
	last_output_stride = 0;
	last_output_width = 0;
	last_output_height = 0;
	last_output_pixfmt = 0;
	last_output_num_planes = 0;
	last_dmabuf_plane_offset[0] = 0;
	last_dmabuf_plane_offset[1] = 0;
	last_dmabuf_plane_fd_distinct = false;
	last_capture_pixfmt = 0;
	memset(&last_ctrl_snapshot, 0, sizeof(last_ctrl_snapshot));
	mock_advertise_mplane = false;
	inject_qbuf_errno = 0;
	inject_cap_error_flag = false;
	inject_poll_timeout = false;
	inject_bframes_reject = false;
	inject_filler = false;
	inject_sfmt_clamp_height = false;
	inject_force_keyframe_eopnotsupp = false;
	inject_gop_size_clamp = 0;
	fast_clock = false;
	mock_clock_ns = 1000000000ull;
	poll_waiting_count = 0;
	poll_barrier_target = 0;
	poll_barrier_arrived = 0;
	poll_max_concurrent = 0;
	pthread_mutex_unlock(&mock_lock);
}

static void assert_no_leaks(void)
{
	pthread_mutex_lock(&mock_lock);
	for (unsigned int i = 0; i < MAX_FDS; i++)
		assert(!mock_fds[i].live);
	for (unsigned int i = 0; i < MAX_MAPS; i++)
		assert(!mock_maps[i].ptr);
	assert(engine_sessions[0] == 0);
	assert(engine_sessions[1] == 0);
	assert(engine_sessions[2] == 0);
	pthread_mutex_unlock(&mock_lock);
}

static bool is_mock_fd(int fd)
{
	return fd >= FD_BASE && fd < FD_BASE + MAX_FDS;
}

static struct mock_fd *get_mock_fd(int fd)
{
	assert(is_mock_fd(fd));
	struct mock_fd *f = &mock_fds[fd - FD_BASE];
	assert(f->live);
	return f;
}

static int alloc_mock_fd(enum mock_fd_kind kind, int engine)
{
	for (unsigned int i = 0; i < MAX_FDS; i++) {
		if (!mock_fds[i].live) {
			struct mock_fd *f = &mock_fds[i];

			memset(f, 0, sizeof(*f));
			f->live = true;
			f->kind = kind;
			f->engine = engine;
			f->dmabuf_idx = -1;
			f->pending_cap_idx = -1;

			/* Match ave_reset_fmts() defaults on T6041 (9003 layout):
			 * starts on HEVC CAPTURE, NV12 OUTPUT, 1920x1080. */
			f->cap_fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
			f->cap_fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_HEVC;
			f->cap_fmt.fmt.pix_mp.width = 1920;
			f->cap_fmt.fmt.pix_mp.height = 1080;
			f->cap_fmt.fmt.pix_mp.num_planes = 1;
			f->cap_fmt.fmt.pix_mp.plane_fmt[0].sizeimage = AVE_CAP_SIZE;

			f->out_fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
			f->out_fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
			f->out_fmt.fmt.pix_mp.width = 1920;
			f->out_fmt.fmt.pix_mp.height = 1080;
			f->out_fmt.fmt.pix_mp.num_planes = 1;
			f->out_fmt.fmt.pix_mp.plane_fmt[0].bytesperline = 1920;
			f->out_fmt.fmt.pix_mp.plane_fmt[0].sizeimage =
				1920u * ALIGN_UP(1080u, 16u) * 3u / 2u;

			f->b_frames = 3;
			f->header_mode = V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME;
			f->gop_size = 0;
			f->bitrate_mode = V4L2_MPEG_VIDEO_BITRATE_MODE_VBR;
			f->bitrate = 4000000;
			f->bitrate_peak = 0;
			f->constant_quality = 50;
			f->h264_profile = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH;
			f->h264_level = V4L2_MPEG_VIDEO_H264_LEVEL_4_1;
			f->hevc_profile = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN;
			f->hevc_level = V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1;
			f->fps_num = 30;
			f->fps_den = 1;
			return FD_BASE + (int)i;
		}
	}
	abort();
}

static int create_mock_dmabuf_locked(size_t size, const uint8_t *init_data)
{
	int db_idx = -1;

	for (unsigned int i = 0; i < MAX_DMABUFS; i++) {
		if (!mock_dmabufs[i].used) {
			db_idx = (int)i;
			break;
		}
	}
	assert(db_idx >= 0);

	mock_dmabufs[db_idx].used = true;
	mock_dmabufs[db_idx].refs = 1;
	mock_dmabufs[db_idx].size = size;
	mock_dmabufs[db_idx].data = calloc(1, size);
	assert(mock_dmabufs[db_idx].data);
	if (init_data)
		memcpy(mock_dmabufs[db_idx].data, init_data, size);

	int fd = alloc_mock_fd(MOCK_FD_DMABUF, -1);
	mock_fds[fd - FD_BASE].dmabuf_idx = db_idx;
	return fd;
}

static int create_mock_dmabuf(size_t size, const uint8_t *init_data)
{
	pthread_mutex_lock(&mock_lock);
	int fd = create_mock_dmabuf_locked(size, init_data);
	pthread_mutex_unlock(&mock_lock);
	return fd;
}

static uint8_t *mock_dmabuf_ptr_locked(int fd, size_t *size_out)
{
	struct mock_fd *f = get_mock_fd(fd);
	assert(f->kind == MOCK_FD_DMABUF);
	struct mock_dmabuf *db = &mock_dmabufs[f->dmabuf_idx];
	assert(db->used);
	if (size_out)
		*size_out = db->size;
	return db->data;
}

static uint8_t *mock_dmabuf_ptr(int fd, size_t *size_out)
{
	pthread_mutex_lock(&mock_lock);
	uint8_t *p = mock_dmabuf_ptr_locked(fd, size_out);
	pthread_mutex_unlock(&mock_lock);
	return p;
}

static void release_mock_fd(struct mock_fd *f)
{
	if (f->kind == MOCK_FD_AVE || f->kind == MOCK_FD_AVE_SMALL) {
		if (f->session_active) {
			assert(engine_sessions[f->engine] > 0);
			engine_sessions[f->engine]--;
			f->session_active = false;
		}
		for (unsigned int b = 0; b < MAX_BUFS; b++) {
			free(f->out_bufs[b].data);
			f->out_bufs[b].data = NULL;
			free(f->cap_bufs[b].data);
			f->cap_bufs[b].data = NULL;
		}
	} else if (f->kind == MOCK_FD_DMABUF) {
		struct mock_dmabuf *db = &mock_dmabufs[f->dmabuf_idx];
		assert(db->used && db->refs > 0);
		if (--db->refs == 0) {
			free(db->data);
			memset(db, 0, sizeof(*db));
		}
	}
	f->live = false;
}

static void track_map(void *ptr, size_t len)
{
	for (unsigned int i = 0; i < MAX_MAPS; i++) {
		if (!mock_maps[i].ptr) {
			mock_maps[i].ptr = ptr;
			mock_maps[i].len = len;
			return;
		}
	}
	abort();
}

static bool untrack_map(void *ptr, size_t len)
{
	for (unsigned int i = 0; i < MAX_MAPS; i++) {
		if (mock_maps[i].ptr == ptr) {
			assert(mock_maps[i].len == len);
			mock_maps[i].ptr = NULL;
			mock_maps[i].len = 0;
			return true;
		}
	}
	return false;
}

/* --- Wrapped syscalls --- */

int __wrap_clock_gettime(clockid_t clk, struct timespec *ts)
{
	if (!fast_clock || clk != CLOCK_MONOTONIC)
		return __real_clock_gettime(clk, ts);
	mock_clock_ns += 500000000ull; /* +500 ms per tick */
	ts->tv_sec = (time_t)(mock_clock_ns / 1000000000ull);
	ts->tv_nsec = (long)(mock_clock_ns % 1000000000ull);
	return 0;
}

int __wrap_access(const char *path, int mode)
{
	if (!strcmp(path, "mock-ave0") || !strcmp(path, "mock-ave1") ||
	    !strcmp(path, "mock-ave-small") || !strcmp(path, "mock-mctf"))
		return 0;
	if (!strncmp(path, "/dev/video", 10) || !strncmp(path, "/dev/media", 10)) {
		errno = ENOENT;
		return -1;
	}
	return __real_access(path, mode);
}

int __wrap_open(const char *path, int flags, ...)
{
	if (!strcmp(path, "mock-ave0")) {
		assert(flags & O_CLOEXEC);
		if (open_fail_engine[0]) {
			errno = ENODEV;
			return -1;
		}
		pthread_mutex_lock(&mock_lock);
		int fd = alloc_mock_fd(MOCK_FD_AVE, 0);
		pthread_mutex_unlock(&mock_lock);
		return fd;
	}
	if (!strcmp(path, "mock-ave1")) {
		assert(flags & O_CLOEXEC);
		if (open_fail_engine[1]) {
			errno = ENODEV;
			return -1;
		}
		pthread_mutex_lock(&mock_lock);
		int fd = alloc_mock_fd(MOCK_FD_AVE, 1);
		pthread_mutex_unlock(&mock_lock);
		return fd;
	}
	if (!strcmp(path, "mock-ave-small")) {
		assert(flags & O_CLOEXEC);
		pthread_mutex_lock(&mock_lock);
		int fd = alloc_mock_fd(MOCK_FD_AVE_SMALL, 2);
		pthread_mutex_unlock(&mock_lock);
		return fd;
	}
	if (!strcmp(path, "mock-mctf")) {
		assert(flags & O_CLOEXEC);
		pthread_mutex_lock(&mock_lock);
		int fd = alloc_mock_fd(MOCK_FD_MCTF, -1);
		pthread_mutex_unlock(&mock_lock);
		return fd;
	}
	if (!strncmp(path, "/dev/video", 10) || !strncmp(path, "/dev/media", 10)) {
		errno = ENOENT;
		return -1;
	}
	mode_t mode = 0;
	if (flags & O_CREAT) {
		va_list ap;
		va_start(ap, flags);
		mode = va_arg(ap, mode_t);
		va_end(ap);
	}
	return __real_open(path, flags, mode);
}

int __wrap_open64(const char *path, int flags, ...)
{
	mode_t mode = 0;
	if (flags & O_CREAT) {
		va_list ap;
		va_start(ap, flags);
		mode = va_arg(ap, mode_t);
		va_end(ap);
	}
	return __wrap_open(path, flags, mode);
}

int __wrap___open_2(const char *path, int flags)
{
	return __wrap_open(path, flags);
}

int __wrap___open64_2(const char *path, int flags)
{
	return __wrap_open(path, flags);
}

int __wrap_close(int fd)
{
	if (is_mock_fd(fd)) {
		pthread_mutex_lock(&mock_lock);
		release_mock_fd(get_mock_fd(fd));
		pthread_mutex_unlock(&mock_lock);
		return 0;
	}
	return __real_close(fd);
}

static int dup_mock_fd(int fd)
{
	pthread_mutex_lock(&mock_lock);
	struct mock_fd *src = get_mock_fd(fd);
	assert(src->kind == MOCK_FD_DMABUF);
	struct mock_dmabuf *db = &mock_dmabufs[src->dmabuf_idx];
	assert(db->used);
	db->refs++;
	int nfd = alloc_mock_fd(MOCK_FD_DMABUF, -1);
	mock_fds[nfd - FD_BASE].dmabuf_idx = src->dmabuf_idx;
	pthread_mutex_unlock(&mock_lock);
	return nfd;
}

int __wrap_dup(int fd)
{
	if (is_mock_fd(fd))
		return dup_mock_fd(fd);
	return __real_dup(fd);
}

int __wrap_fcntl(int fd, int cmd, ...)
{
	unsigned long arg = 0;
	va_list ap;
	va_start(ap, cmd);
	arg = va_arg(ap, unsigned long);
	va_end(ap);

	if (is_mock_fd(fd)) {
		assert(cmd == F_DUPFD_CLOEXEC || cmd == F_DUPFD);
		return dup_mock_fd(fd);
	}
	return __real_fcntl(fd, cmd, arg);
}

int __wrap_fcntl64(int fd, int cmd, ...)
{
	unsigned long arg = 0;
	va_list ap;
	va_start(ap, cmd);
	arg = va_arg(ap, unsigned long);
	va_end(ap);

	if (is_mock_fd(fd)) {
		assert(cmd == F_DUPFD_CLOEXEC || cmd == F_DUPFD);
		return dup_mock_fd(fd);
	}
	return __real_fcntl64(fd, cmd, arg);
}

off_t __wrap_lseek(int fd, off_t offset, int whence)
{
	if (!is_mock_fd(fd))
		return __real_lseek(fd, offset, whence);

	pthread_mutex_lock(&mock_lock);
	struct mock_fd *f = get_mock_fd(fd);
	if (f->kind != MOCK_FD_DMABUF) {
		pthread_mutex_unlock(&mock_lock);
		errno = ESPIPE;
		return (off_t)-1;
	}
	struct mock_dmabuf *db = &mock_dmabufs[f->dmabuf_idx];
	assert(db->used);
	off_t pos;
	if (whence == SEEK_SET)
		pos = offset;
	else if (whence == SEEK_END)
		pos = (off_t)db->size + offset;
	else if (whence == SEEK_CUR)
		pos = f->dmabuf_pos + offset;
	else {
		pthread_mutex_unlock(&mock_lock);
		errno = EINVAL;
		return (off_t)-1;
	}
	if (pos < 0) {
		pthread_mutex_unlock(&mock_lock);
		errno = EINVAL;
		return (off_t)-1;
	}
	f->dmabuf_pos = pos;
	pthread_mutex_unlock(&mock_lock);
	return pos;
}

off64_t __wrap_lseek64(int fd, off64_t offset, int whence)
{
	return (off64_t)__wrap_lseek(fd, (off_t)offset, whence);
}

void *__wrap_mmap(void *addr, size_t len, int prot, int flags, int fd, off_t off)
{
	if (!is_mock_fd(fd))
		return __real_mmap(addr, len, prot, flags, fd, off);

	pthread_mutex_lock(&mock_lock);
	struct mock_fd *f = get_mock_fd(fd);

	if (f->kind == MOCK_FD_DMABUF) {
		struct mock_dmabuf *db = &mock_dmabufs[f->dmabuf_idx];
		assert(db->used && off == 0 && len <= db->size);
		track_map(db->data, len);
		void *ret = db->data;
		pthread_mutex_unlock(&mock_lock);
		return ret;
	}

	assert(f->kind == MOCK_FD_AVE || f->kind == MOCK_FD_AVE_SMALL);
	uint32_t uoff = (uint32_t)off;
	unsigned int idx = (uoff >> 20) & 0xffu;
	struct mock_buf *mb;

	if ((uoff & 0xf0000000u) == 0x10000000u) {
		assert(idx < f->nb_out_bufs);
		mb = &f->out_bufs[idx];
	} else {
		assert((uoff & 0xf0000000u) == 0x20000000u);
		assert(idx < f->nb_cap_bufs);
		mb = &f->cap_bufs[idx];
	}
	assert(len == mb->size && mb->data != NULL);
	track_map(mb->data, len);
	void *ret = mb->data;
	pthread_mutex_unlock(&mock_lock);
	return ret;
}

void *__wrap_mmap64(void *addr, size_t len, int prot, int flags, int fd, off_t off)
{
	return __wrap_mmap(addr, len, prot, flags, fd, off);
}

int __wrap_munmap(void *addr, size_t len)
{
	pthread_mutex_lock(&mock_lock);
	bool tracked = untrack_map(addr, len);
	pthread_mutex_unlock(&mock_lock);
	if (tracked)
		return 0;
	return __real_munmap(addr, len);
}

static void ave_produce_frame(struct mock_fd *f, int cap_idx,
			      uint8_t y_sample, uint8_t uv_sample)
{
	struct mock_buf *cb = &f->cap_bufs[cap_idx];
	uint8_t *p = cb->data;
	size_t n = 0;
	bool is_idr = (f->frame_seq == 0) || f->force_keyframe_next;
	bool is_hevc = f->cap_fmt.fmt.pix_mp.pixelformat == V4L2_PIX_FMT_HEVC;

	f->force_keyframe_next = false;

	if (is_hevc) {
		if (is_idr) {
			/* VPS + SPS + PPS + IDR_W_RADL */
			uint8_t hdr[] = {
				0x00, 0x00, 0x00, 0x01, 0x40, 0x01,
				(uint8_t)f->hevc_profile,
				0x00, 0x00, 0x00, 0x01, 0x42, 0x01, 0x01,
				0x00, 0x00, 0x00, 0x01, 0x44, 0x01, 0xc0,
				0x00, 0x00, 0x00, 0x01, 0x26, 0x01,
			};
			memcpy(p + n, hdr, sizeof(hdr));
			n += sizeof(hdr);
			cb->flags = V4L2_BUF_FLAG_KEYFRAME;
		} else {
			/* TRAIL_R */
			uint8_t hdr[] = { 0x00, 0x00, 0x00, 0x01, 0x02, 0x01 };
			memcpy(p + n, hdr, sizeof(hdr));
			n += sizeof(hdr);
			cb->flags = V4L2_BUF_FLAG_PFRAME;
		}
		p[n++] = (uint8_t)(f->frame_seq & 0xffu);
		p[n++] = y_sample;
		p[n++] = uv_sample;
		p[n++] = (uint8_t)f->constant_quality;
		p[n++] = (uint8_t)f->prioritize_speed;
	} else {
		if (is_idr) {
			/* SPS + PPS + IDR */
			uint8_t hdr[] = {
				0x00, 0x00, 0x00, 0x01, 0x67,
				(uint8_t)f->h264_profile,
				(uint8_t)f->h264_level,
				0x00, 0x00, 0x00, 0x01, 0x68, 0xce,
				0x00, 0x00, 0x00, 0x01, 0x65,
			};
			memcpy(p + n, hdr, sizeof(hdr));
			n += sizeof(hdr);
			cb->flags = V4L2_BUF_FLAG_KEYFRAME;
		} else {
			/* Non-IDR P slice */
			uint8_t hdr[] = { 0x00, 0x00, 0x00, 0x01, 0x41 };
			memcpy(p + n, hdr, sizeof(hdr));
			n += sizeof(hdr);
			cb->flags = V4L2_BUF_FLAG_PFRAME;
		}
		p[n++] = (uint8_t)(f->frame_seq & 0xffu);
		p[n++] = y_sample;
		p[n++] = uv_sample;
		p[n++] = (uint8_t)((f->bitrate / 100000) & 0xff);
		p[n++] = (uint8_t)((f->bitrate_peak / 100000) & 0xff);
	}

	/* CBR padding as ave-sess.c writes it: a filler data NAL unit. */
	if (inject_filler && !is_hevc &&
	    f->bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR) {
		uint8_t filler[] = { 0x00, 0x00, 0x00, 0x01, 0x0c, 0xff, 0xff, 0xff, 0x80 };
		memcpy(p + n, filler, sizeof(filler));
		n += sizeof(filler);
	}

	if (inject_cap_error_flag)
		cb->flags |= V4L2_BUF_FLAG_ERROR;

	cb->bytesused = (uint32_t)n;
	cb->data_offset = 0;
	cb->queued = false;
	cb->ready = true;
	f->frame_seq++;
	last_ctrl_snapshot = *f;
}

static int ave_ioctl(struct mock_fd *f, unsigned long req, void *arg)
{
	switch (req) {
	case VIDIOC_QUERYCAP: {
		struct v4l2_capability *cap = arg;
		memset(cap, 0, sizeof(*cap));
		snprintf((char *)cap->driver, sizeof(cap->driver), "apple-ave");
		snprintf((char *)cap->card, sizeof(cap->card), "%s",
			 f->kind == MOCK_FD_MCTF ? "Apple AVE MCTF" :
						   "Apple AVE video encoder");
		cap->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
		cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;
		return 0;
	}
	case VIDIOC_ENUM_FMT: {
		struct v4l2_fmtdesc *d = arg;

		if (f->kind == MOCK_FD_MCTF) {
			if (d->index == 0 &&
			    (d->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE ||
			     d->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)) {
				d->pixelformat = V4L2_PIX_FMT_NV12;
				d->flags = 0;
				return 0;
			}
			errno = EINVAL;
			return -1;
		}

		if (d->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
			if (d->index == 0) {
				d->pixelformat = V4L2_PIX_FMT_H264;
				d->flags = V4L2_FMT_FLAG_COMPRESSED;
				return 0;
			}
			if (d->index == 1) {
				d->pixelformat = V4L2_PIX_FMT_HEVC;
				d->flags = V4L2_FMT_FLAG_COMPRESSED;
				return 0;
			}
		} else if (d->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
			uint32_t fmts[4];
			unsigned int n = 0;
			bool is_hevc = f->cap_fmt.fmt.pix_mp.pixelformat == V4L2_PIX_FMT_HEVC;

			fmts[n++] = V4L2_PIX_FMT_NV12;
			if (mock_advertise_mplane)
				fmts[n++] = V4L2_PIX_FMT_NV12M;
			if (is_hevc) {
				fmts[n++] = V4L2_PIX_FMT_P010;
				if (mock_advertise_mplane)
					fmts[n++] = V4L2_PIX_FMT_P010M;
			}
			if (d->index < n) {
				d->pixelformat = fmts[d->index];
				d->flags = 0;
				return 0;
			}
		}
		errno = EINVAL;
		return -1;
	}
	case VIDIOC_ENUM_FRAMESIZES: {
		struct v4l2_frmsizeenum *fs = arg;
		if (fs->index != 0) {
			errno = EINVAL;
			return -1;
		}
		if (fs->pixel_format != V4L2_PIX_FMT_H264 &&
		    fs->pixel_format != V4L2_PIX_FMT_HEVC &&
		    fs->pixel_format != V4L2_PIX_FMT_NV12 &&
		    fs->pixel_format != V4L2_PIX_FMT_P010) {
			errno = EINVAL;
			return -1;
		}
		fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
		fs->stepwise.min_width = 320;
		fs->stepwise.max_width = f->kind == MOCK_FD_AVE_SMALL ? 1280 : 4096;
		fs->stepwise.step_width = 2;
		fs->stepwise.min_height = 240;
		fs->stepwise.max_height = f->kind == MOCK_FD_AVE_SMALL ? 720 : 2304;
		fs->stepwise.step_height = 2;
		return 0;
	}
	case VIDIOC_QUERY_EXT_CTRL: {
		struct v4l2_query_ext_ctrl *q = arg;
		if (q->id == V4L2_CID_MPEG_VIDEO_BITRATE_MODE) {
			q->minimum = V4L2_MPEG_VIDEO_BITRATE_MODE_VBR;
			q->maximum = V4L2_MPEG_VIDEO_BITRATE_MODE_CQ;
			return 0;
		}
		if (q->id == V4L2_CID_APPLE_AVE_PRIORITIZE_SPEED) {
			q->minimum = 0;
			q->maximum = 1;
			return 0;
		}
		if (q->id == V4L2_CID_MPEG_VIDEO_GOP_SIZE) {
			q->minimum = 0;
			q->maximum = 65535;
			return 0;
		}
		errno = EINVAL;
		return -1;
	}
	case VIDIOC_QUERYMENU: {
		struct v4l2_querymenu *m = arg;
		if (m->id == V4L2_CID_MPEG_VIDEO_BITRATE_MODE &&
		    (m->index == V4L2_MPEG_VIDEO_BITRATE_MODE_VBR ||
		     m->index == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR ||
		     m->index == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ))
			return 0;
		if (m->id == V4L2_CID_MPEG_VIDEO_HEVC_PROFILE &&
		    (m->index == V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN ||
		     m->index == V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10))
			return 0;
		errno = EINVAL;
		return -1;
	}
	case VIDIOC_S_FMT: {
		struct v4l2_format *fmt = arg;
		uint32_t max_w = f->kind == MOCK_FD_AVE_SMALL ? 1280u : 4096u;
		uint32_t max_h = f->kind == MOCK_FD_AVE_SMALL ? 720u : 2304u;

		if (fmt->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
			uint32_t pf = fmt->fmt.pix_mp.pixelformat;
			if (pf != V4L2_PIX_FMT_H264 && pf != V4L2_PIX_FMT_HEVC) {
				errno = EINVAL;
				return -1;
			}
			uint32_t w = fmt->fmt.pix_mp.width;
			uint32_t h = fmt->fmt.pix_mp.height;
			if (w < 320) w = 320;
			if (w > max_w) w = max_w;
			if (h < 240) h = 240;
			if (h > max_h) h = max_h;
			w = (w + 1u) & ~1u;
			h = (h + 1u) & ~1u;
			if (pf == V4L2_PIX_FMT_HEVC && (uint64_t)w * h > 8912896ull)
				h = (uint32_t)(8912896ull / w) & ~1u;
			fmt->fmt.pix_mp.width = w;
			fmt->fmt.pix_mp.height = h;
			fmt->fmt.pix_mp.num_planes = 1;
			fmt->fmt.pix_mp.plane_fmt[0].bytesperline = 0;
			fmt->fmt.pix_mp.plane_fmt[0].sizeimage = AVE_CAP_SIZE;
			f->cap_fmt = *fmt;
			last_capture_pixfmt = pf;
			return 0;
		}
		if (fmt->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
			uint32_t pf = fmt->fmt.pix_mp.pixelformat;
			uint32_t cap_pf = f->cap_fmt.fmt.pix_mp.pixelformat;
			if (!mock_advertise_mplane &&
			    (pf == V4L2_PIX_FMT_NV12M || pf == V4L2_PIX_FMT_P010M))
				pf = V4L2_PIX_FMT_NV12;
			if ((pf == V4L2_PIX_FMT_P010 || pf == V4L2_PIX_FMT_P010M) &&
			    cap_pf != V4L2_PIX_FMT_HEVC)
				pf = V4L2_PIX_FMT_NV12;
			if (pf != V4L2_PIX_FMT_NV12 && pf != V4L2_PIX_FMT_P010 &&
			    pf != V4L2_PIX_FMT_NV12M && pf != V4L2_PIX_FMT_P010M)
				pf = V4L2_PIX_FMT_NV12;
			bool two_plane = (pf == V4L2_PIX_FMT_NV12M ||
					  pf == V4L2_PIX_FMT_P010M);
			bool is10 = (pf == V4L2_PIX_FMT_P010 ||
				     pf == V4L2_PIX_FMT_P010M);
			uint32_t w = fmt->fmt.pix_mp.width;
			uint32_t h = fmt->fmt.pix_mp.height;
			if (w < 320) w = 320;
			if (w > max_w) w = max_w;
			if (h < 240) h = 240;
			if (h > max_h) h = max_h;
			w = (w + 1u) & ~1u;
			h = (h + 1u) & ~1u;
			if (cap_pf == V4L2_PIX_FMT_HEVC && (uint64_t)w * h > 8912896ull)
				h = (uint32_t)(8912896ull / w) & ~1u;
			if (inject_sfmt_clamp_height && h > 240)
				h -= 16;
			uint32_t sample = is10 ? 2u : 1u;
			uint32_t min_stride = ALIGN_UP(w * sample, AVE_STRIDE_ALIGN);
			uint32_t req_stride = fmt->fmt.pix_mp.plane_fmt[0].bytesperline;
			uint32_t stride = req_stride > min_stride ?
					  ALIGN_UP(req_stride, AVE_STRIDE_ALIGN) :
					  min_stride;
			if (stride > 2u * 4096u * sample)
				stride = 2u * 4096u * sample;

			fmt->fmt.pix_mp.pixelformat = pf;
			fmt->fmt.pix_mp.width = w;
			fmt->fmt.pix_mp.height = h;
			if (two_plane) {
				uint32_t req_stride1 = fmt->fmt.pix_mp.plane_fmt[1].bytesperline;
				uint32_t stride1 = req_stride1 > min_stride ?
						   ALIGN_UP(req_stride1, AVE_STRIDE_ALIGN) :
						   min_stride;
				if (stride1 > 2u * 4096u * sample)
					stride1 = 2u * 4096u * sample;
				fmt->fmt.pix_mp.num_planes = 2;
				fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
				fmt->fmt.pix_mp.plane_fmt[0].sizeimage = stride * ALIGN_UP(h, 16u);
				fmt->fmt.pix_mp.plane_fmt[1].bytesperline = stride1;
				fmt->fmt.pix_mp.plane_fmt[1].sizeimage = stride1 * (ALIGN_UP(h, 16u) / 2u);
			} else {
				uint32_t sizeimage = stride * ALIGN_UP(h, 16u) * 3u / 2u;
				fmt->fmt.pix_mp.num_planes = 1;
				fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
				fmt->fmt.pix_mp.plane_fmt[0].sizeimage = sizeimage;
			}
			f->out_fmt = *fmt;
			f->cap_fmt.fmt.pix_mp.width = w;
			f->cap_fmt.fmt.pix_mp.height = h;
			if (is10)
				f->hevc_profile = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10;
			last_output_stride = stride;
			last_output_width = w;
			last_output_height = h;
			last_output_pixfmt = pf;
			last_output_num_planes = fmt->fmt.pix_mp.num_planes;
			return 0;
		}
		errno = EINVAL;
		return -1;
	}
	case VIDIOC_G_FMT: {
		struct v4l2_format *fmt = arg;
		if (fmt->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
			*fmt = f->cap_fmt;
			return 0;
		}
		if (fmt->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
			*fmt = f->out_fmt;
			return 0;
		}
		errno = EINVAL;
		return -1;
	}
	case VIDIOC_S_PARM: {
		struct v4l2_streamparm *p = arg;
		if (p->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
			f->fps_den = p->parm.output.timeperframe.numerator;
			f->fps_num = p->parm.output.timeperframe.denominator;
			return 0;
		}
		errno = EINVAL;
		return -1;
	}
	case VIDIOC_G_CTRL: {
		struct v4l2_control *c = arg;
		if (c->id == V4L2_CID_MPEG_VIDEO_B_FRAMES) {
			c->value = f->b_frames;
			return 0;
		}
		errno = EINVAL;
		return -1;
	}
	case VIDIOC_S_CTRL: {
		struct v4l2_control *c = arg;
		bool live_ctrl = c->id == V4L2_CID_MPEG_VIDEO_BITRATE ||
				 c->id == V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME;
		if ((f->out_streaming || f->cap_streaming) && !live_ctrl) {
			errno = EBUSY;
			return -1;
		}
		switch (c->id) {
		case V4L2_CID_MPEG_VIDEO_B_FRAMES:
			if (inject_bframes_reject) {
				errno = EINVAL;
				return -1;
			}
			f->b_frames = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_HEADER_MODE:
			f->header_mode = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
			if (inject_gop_size_clamp > 0 && c->value > inject_gop_size_clamp)
				c->value = inject_gop_size_clamp;
			f->gop_size = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
			f->bitrate_mode = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_BITRATE:
			f->bitrate_writes++;
			if (inject_bitrate_errno) {
				errno = inject_bitrate_errno;
				if (!inject_bitrate_persist)
					inject_bitrate_errno = 0;
				return -1;
			}
			f->bitrate = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_BITRATE_PEAK:
			f->bitrate_peak = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY:
			f->constant_quality = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
			f->force_keyframe_count++;
			if (inject_force_keyframe_eopnotsupp) {
				errno = EOPNOTSUPP;
				return -1;
			}
			f->force_keyframe_next = true;
			return 0;
		case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
			f->h264_profile = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
			f->h264_level = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
			f->h264_min_qp = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
			f->h264_max_qp = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_HEVC_PROFILE:
			f->hevc_profile = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_HEVC_LEVEL:
			f->hevc_level = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP:
			f->hevc_min_qp = c->value;
			return 0;
		case V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP:
			f->hevc_max_qp = c->value;
			return 0;
		case V4L2_CID_APPLE_AVE_PRIORITIZE_SPEED:
			f->prioritize_speed = c->value;
			return 0;
		default:
			errno = EINVAL;
			return -1;
		}
	}
	case VIDIOC_REQBUFS: {
		struct v4l2_requestbuffers *rb = arg;
		if (rb->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
			unsigned int n = rb->count < AVE_MIN_OUT_BUFS ?
					 AVE_MIN_OUT_BUFS : rb->count;
			if (n > MAX_BUFS)
				n = MAX_BUFS;
			rb->count = n;
			f->out_mem = rb->memory;
			f->nb_out_bufs = n;
			uint32_t sz0 = f->out_fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
			uint32_t sz1 = f->out_fmt.fmt.pix_mp.num_planes == 2 ?
				       f->out_fmt.fmt.pix_mp.plane_fmt[1].sizeimage : 0;
			for (unsigned int i = 0; i < n; i++) {
				free(f->out_bufs[i].data);
				f->out_bufs[i].data = rb->memory == V4L2_MEMORY_MMAP ?
						      calloc(1, sz0) : NULL;
				f->out_bufs[i].size = sz0;
				f->out_bufs[i].plane_size[0] = sz0;
				f->out_bufs[i].plane_size[1] = sz1;
				f->out_bufs[i].offset = 0x10000000u | (i << 20);
				f->out_bufs[i].queued = false;
				f->out_bufs[i].ready = false;
			}
			return 0;
		}
		if (rb->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
			unsigned int n = rb->count < 2 ? 2 : rb->count;
			if (n > MAX_BUFS)
				n = MAX_BUFS;
			rb->count = n;
			f->nb_cap_bufs = n;
			uint32_t sz = f->cap_fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
			for (unsigned int i = 0; i < n; i++) {
				free(f->cap_bufs[i].data);
				f->cap_bufs[i].data = calloc(1, sz);
				f->cap_bufs[i].size = sz;
				f->cap_bufs[i].offset = 0x20000000u | (i << 20);
				f->cap_bufs[i].queued = false;
				f->cap_bufs[i].ready = false;
			}
			return 0;
		}
		errno = EINVAL;
		return -1;
	}
	case VIDIOC_QUERYBUF: {
		struct v4l2_buffer *b = arg;
		if (b->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
		    b->index < f->nb_out_bufs) {
			unsigned int np = f->out_fmt.fmt.pix_mp.num_planes ?
					  f->out_fmt.fmt.pix_mp.num_planes : 1;
			b->length = np;
			for (unsigned int p = 0; p < np; p++) {
				b->m.planes[p].length = (uint32_t)f->out_bufs[b->index].plane_size[p];
				b->m.planes[p].m.mem_offset = f->out_bufs[b->index].offset + (p << 16);
			}
			return 0;
		}
		if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
		    b->index < f->nb_cap_bufs) {
			b->length = 1;
			b->m.planes[0].length = (uint32_t)f->cap_bufs[b->index].size;
			b->m.planes[0].m.mem_offset = f->cap_bufs[b->index].offset;
			return 0;
		}
		errno = EINVAL;
		return -1;
	}
	case VIDIOC_EXPBUF: {
		struct v4l2_exportbuffer *eb = arg;
		assert(eb->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
		unsigned int np = f->out_fmt.fmt.pix_mp.num_planes ?
				  f->out_fmt.fmt.pix_mp.num_planes : 1;
		assert(eb->index < f->nb_out_bufs && eb->plane < np);
		eb->fd = create_mock_dmabuf_locked(f->out_bufs[eb->index].plane_size[eb->plane], NULL);
		return 0;
	}
	case VIDIOC_STREAMON: {
		enum v4l2_buf_type t = *(enum v4l2_buf_type *)arg;
		if (t == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
			f->out_streaming = true;
		else if (t == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			f->cap_streaming = true;
		else {
			errno = EINVAL;
			return -1;
		}
		if (f->out_streaming && f->cap_streaming && !f->session_active) {
			/* Enforce AVE pixelformat/profile, HEVC 40 Mbps & sample area limits */
			uint32_t out_pf = f->out_fmt.fmt.pix_mp.pixelformat;
			uint32_t cap_pf = f->cap_fmt.fmt.pix_mp.pixelformat;
			if (cap_pf == V4L2_PIX_FMT_HEVC) {
				bool is10 = f->hevc_profile == V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10;
				uint64_t fs = (uint64_t)ALIGN_UP(f->out_fmt.fmt.pix_mp.width, 16u) *
					      ALIGN_UP(f->out_fmt.fmt.pix_mp.height, 16u);
				bool out_is10 = (out_pf == V4L2_PIX_FMT_P010 ||
						 out_pf == V4L2_PIX_FMT_P010M);
				if (out_is10 != is10 ||
				    fs > 8912896ull ||
				    (f->bitrate_mode != V4L2_MPEG_VIDEO_BITRATE_MODE_CQ &&
				     f->bitrate > 40000000)) {
					if (t == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
						f->cap_streaming = false;
					else
						f->out_streaming = false;
					errno = EINVAL;
					return -1;
				}
			} else if (out_pf == V4L2_PIX_FMT_P010 ||
				   out_pf == V4L2_PIX_FMT_P010M) {
				errno = EINVAL;
				return -1;
			}
			if (engine_sessions[f->engine] >= engine_limit[f->engine]) {
				if (t == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
					f->cap_streaming = false;
				else
					f->out_streaming = false;
				errno = EBUSY;
				return -1;
			}
			engine_sessions[f->engine]++;
			f->session_active = true;
			last_engine_used = f->engine;
		}
		return 0;
	}
	case VIDIOC_STREAMOFF: {
		enum v4l2_buf_type t = *(enum v4l2_buf_type *)arg;
		if (t == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
			f->out_streaming = false;
		else if (t == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
			f->cap_streaming = false;
		if (!f->out_streaming && !f->cap_streaming && f->session_active) {
			assert(engine_sessions[f->engine] > 0);
			engine_sessions[f->engine]--;
			f->session_active = false;
		}
		return 0;
	}
	case VIDIOC_QBUF: {
		struct v4l2_buffer *b = arg;
		if (inject_qbuf_errno) {
			errno = inject_qbuf_errno;
			return -1;
		}
		if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
			assert(b->index < f->nb_cap_bufs);
			f->cap_bufs[b->index].queued = true;
			f->cap_bufs[b->index].ready = false;
			f->pending_cap_idx = (int)b->index;
			return 0;
		}
		if (b->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
			assert(b->index < f->nb_out_bufs);
			assert(f->pending_cap_idx >= 0);
			uint32_t stride = f->out_fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
			uint32_t height = f->out_fmt.fmt.pix_mp.height;
			uint32_t sizeimage = f->out_fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
			uint8_t y_sample = 0, uv_sample = 0;

			last_output_memory = b->memory;
			if (b->memory == V4L2_MEMORY_DMABUF &&
			    f->out_fmt.fmt.pix_mp.num_planes == 2) {
				size_t db0_sz = 0, db1_sz = 0;
				uint32_t stride1 = f->out_fmt.fmt.pix_mp.plane_fmt[1].bytesperline;
				uint32_t sizeimage1 = f->out_fmt.fmt.pix_mp.plane_fmt[1].sizeimage;
				uint8_t *db0 = mock_dmabuf_ptr_locked(b->m.planes[0].m.fd, &db0_sz);
				uint8_t *db1 = mock_dmabuf_ptr_locked(b->m.planes[1].m.fd, &db1_sz);
				uint32_t off0 = b->m.planes[0].data_offset;
				uint32_t off1 = b->m.planes[1].data_offset;
				assert(b->length == 2);
				assert((off0 & 63u) == 0 && (off1 & 63u) == 0);
				assert((stride & 63u) == 0 && (stride1 & 63u) == 0);
				assert(b->m.planes[0].bytesused == off0 + sizeimage);
				assert(b->m.planes[1].bytesused == off1 + sizeimage1);
				assert(b->m.planes[0].length <= db0_sz &&
				       b->m.planes[0].bytesused <= b->m.planes[0].length);
				assert(b->m.planes[1].length <= db1_sz &&
				       b->m.planes[1].bytesused <= b->m.planes[1].length);
				y_sample = db0[off0];
				uv_sample = db1[off1];
				last_dmabuf_data_offset = off0;
				last_dmabuf_plane_offset[0] = off0;
				last_dmabuf_plane_offset[1] = off1;
				last_dmabuf_plane_fd_distinct =
					(b->m.planes[0].m.fd != b->m.planes[1].m.fd);
			} else if (b->memory == V4L2_MEMORY_DMABUF) {
				size_t db_sz = 0;
				uint8_t *db = mock_dmabuf_ptr_locked(b->m.planes[0].m.fd, &db_sz);
				uint32_t off = b->m.planes[0].data_offset;
				assert(b->length == 1);
				assert((off & 63u) == 0);
				assert((stride & 63u) == 0);
				assert(b->m.planes[0].bytesused == off + sizeimage);
				assert((size_t)off + sizeimage <= db_sz);
				y_sample = db[off];
				uv_sample = db[off + (size_t)stride * height];
				last_dmabuf_data_offset = off;
				last_dmabuf_plane_offset[0] = off;
				last_dmabuf_plane_offset[1] = 0;
				last_dmabuf_plane_fd_distinct = false;
			} else {
				assert(b->memory == V4L2_MEMORY_MMAP);
				assert(b->m.planes[0].bytesused == sizeimage);
				uint8_t *buf = f->out_bufs[b->index].data;
				y_sample = buf[0];
				uv_sample = buf[(size_t)stride * height];
			}

			f->out_bufs[b->index].flags = 0;
			f->out_bufs[b->index].ready = true;
			frames_in_flight++;
			if (!inject_poll_timeout) {
				ave_produce_frame(f, f->pending_cap_idx, y_sample, uv_sample);
				if (poll_hold_engine[f->engine] || poll_barrier_target > 0) {
					/* Force DQBUF to return EAGAIN once so the
					 * driver enters poll() where the concurrency
					 * test coordinates threads. */
					f->cap_bufs[f->pending_cap_idx].ready = false;
					f->cap_bufs[f->pending_cap_idx].queued = true;
				}
			}
			f->pending_cap_idx = -1;
			return 0;
		}
		errno = EINVAL;
		return -1;
	}
	case VIDIOC_DQBUF: {
		struct v4l2_buffer *b = arg;
		if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
			for (unsigned int i = 0; i < f->nb_cap_bufs; i++) {
				if (f->cap_bufs[i].ready) {
					f->cap_bufs[i].ready = false;
					b->index = i;
					b->flags = f->cap_bufs[i].flags;
					b->m.planes[0].bytesused = f->cap_bufs[i].bytesused;
					b->m.planes[0].data_offset = f->cap_bufs[i].data_offset;
					return 0;
				}
			}
			errno = EAGAIN;
			return -1;
		}
		if (b->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
			assert(b->length == f->out_fmt.fmt.pix_mp.num_planes);
			for (unsigned int i = 0; i < f->nb_out_bufs; i++) {
				if (f->out_bufs[i].ready) {
					f->out_bufs[i].ready = false;
					b->index = i;
					b->flags = f->out_bufs[i].flags;
					frames_in_flight--;
					return 0;
				}
			}
			errno = EAGAIN;
			return -1;
		}
		errno = EINVAL;
		return -1;
	}
	default:
		errno = ENOTTY;
		return -1;
	}
}

int __wrap_ioctl(int fd, unsigned long req, ...)
{
	void *arg = NULL;
	va_list ap;
	va_start(ap, req);
	arg = va_arg(ap, void *);
	va_end(ap);

	if (is_mock_fd(fd)) {
		pthread_mutex_lock(&mock_lock);
		int ret = ave_ioctl(get_mock_fd(fd), req, arg);
		int saved_errno = errno;
		pthread_mutex_unlock(&mock_lock);
		errno = saved_errno;
		return ret;
	}
	return __real_ioctl(fd, req, arg);
}

int __wrap_poll(struct pollfd *fds, nfds_t nfds, int timeout)
{
	if (nfds == 1 && is_mock_fd(fds[0].fd)) {
		pthread_mutex_lock(&mock_lock);
		if (inject_poll_timeout) {
			pthread_mutex_unlock(&mock_lock);
			fds[0].revents = 0;
			return 0;
		}
		struct mock_fd *f = get_mock_fd(fds[0].fd);
		if ((fds[0].events & POLLIN) && f->engine >= 0 && f->engine < 3) {
			if (poll_barrier_target > 0) {
				poll_barrier_arrived++;
				if (poll_barrier_arrived > poll_max_concurrent)
					poll_max_concurrent = poll_barrier_arrived;
				pthread_cond_broadcast(&mock_cond);
				while (poll_barrier_arrived < poll_barrier_target)
					pthread_cond_wait(&mock_cond, &mock_lock);
			}
			while (poll_hold_engine[f->engine]) {
				poll_waiting_count++;
				pthread_cond_broadcast(&mock_cond);
				pthread_cond_wait(&mock_cond, &mock_lock);
				poll_waiting_count--;
			}
			for (unsigned int i = 0; i < f->nb_cap_bufs; i++) {
				if (f->cap_bufs[i].queued) {
					f->cap_bufs[i].queued = false;
					f->cap_bufs[i].ready = true;
				}
			}
		}
		short rev = 0;
		if (fds[0].events & POLLIN) {
			for (unsigned int i = 0; i < f->nb_cap_bufs; i++)
				if (f->cap_bufs[i].ready)
					rev |= POLLIN;
		}
		if (fds[0].events & POLLOUT) {
			for (unsigned int i = 0; i < f->nb_out_bufs; i++)
				if (f->out_bufs[i].ready)
					rev |= POLLOUT;
		}
		pthread_mutex_unlock(&mock_lock);
		fds[0].revents = rev;
		return rev ? 1 : 0;
	}
	return __real_poll(fds, nfds, timeout);
}

int __wrap___poll_chk(struct pollfd *fds, nfds_t nfds, int timeout, size_t len)
{
	(void)len;
	return __wrap_poll(fds, nfds, timeout);
}

/* --- VA driver init helper --- */

extern VAStatus __vaDriverInit_1_22(VADriverContextP ctx);
#define V4L2R_TEST_INIT2(M, m) __vaDriverInit_##M##_##m
#define V4L2R_TEST_INIT1(M, m) V4L2R_TEST_INIT2(M, m)
extern VAStatus V4L2R_TEST_INIT1(VA_MAJOR_VERSION, VA_MINOR_VERSION)(VADriverContextP ctx);

static struct VADriverContext g_va;
static struct VADriverVTable g_vt;

static void init_ave_driver(void)
{
	memset(&g_va, 0, sizeof(g_va));
	memset(&g_vt, 0, sizeof(g_vt));
	g_va.vtable = &g_vt;
	setenv("LIBVA_V4L2_REQUEST_MEDIA_PATH", "/nonexistent-media", 1);
	setenv("LIBVA_V4L2_ENCODER_PATH", "mock-mctf:mock-ave0:mock-ave1", 1);
	unsetenv("V4L2R_NO_ENCODE");
	assert(V4L2R_TEST_INIT1(VA_MAJOR_VERSION, VA_MINOR_VERSION)(&g_va) ==
	       VA_STATUS_SUCCESS);
}

static void term_ave_driver(void)
{
	assert(g_vt.vaTerminate(&g_va) == VA_STATUS_SUCCESS);
	assert(g_va.pDriverData == NULL);
}

static void fill_surface_putimage(VASurfaceID sid, uint32_t fourcc,
				  int w, int h, uint8_t y_val, uint8_t uv_val)
{
	VAImageFormat fmt = { .fourcc = fourcc, .byte_order = VA_LSB_FIRST,
			      .bits_per_pixel = fourcc == VA_FOURCC_P010 ? 24 : 12 };
	VAImage img;
	void *ptr = NULL;

	assert(g_vt.vaCreateImage(&g_va, &fmt, w, h, &img) == VA_STATUS_SUCCESS);
	assert(g_vt.vaMapBuffer(&g_va, img.buf, &ptr) == VA_STATUS_SUCCESS);
	uint8_t *p = ptr;
	memset(p + img.offsets[0], y_val, (size_t)img.pitches[0] * (size_t)h);
	memset(p + img.offsets[1], uv_val, (size_t)img.pitches[1] * ((size_t)(h + 1) / 2));
	assert(g_vt.vaUnmapBuffer(&g_va, img.buf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaPutImage(&g_va, sid, img.image_id, 0, 0, w, h, 0, 0, w, h) ==
	       VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyImage(&g_va, img.image_id) == VA_STATUS_SUCCESS);
}

/* --- Test cases --- */

static void test_discovery(void)
{
	init_ave_driver();
	struct v4l2r_driver *drv = v4l2r_driver(&g_va);
	assert(drv->nb_decoders == 0);
	assert(drv->nb_encoders == 2);
	assert(!strcmp(drv->encoders[0].video_path, "mock-ave0"));
	assert(!strcmp(drv->encoders[1].video_path, "mock-ave1"));
	assert(drv->encoders[0].h264 && drv->encoders[0].hevc && drv->encoders[0].hevc_10bit);
	assert(drv->encoders[0].has_prioritize_speed);

	VAProfile profiles[V4L2R_MAX_PROFILES];
	int nprof = 0;
	assert(g_vt.vaQueryConfigProfiles(&g_va, profiles, &nprof) == VA_STATUS_SUCCESS);
	bool seen_h264_main = false, seen_h264_high = false;
	bool seen_hevc_main = false, seen_hevc_10 = false;
	for (int i = 0; i < nprof; i++) {
		if (profiles[i] == VAProfileH264Main) seen_h264_main = true;
		if (profiles[i] == VAProfileH264High) seen_h264_high = true;
		if (profiles[i] == VAProfileHEVCMain) seen_hevc_main = true;
		if (profiles[i] == VAProfileHEVCMain10) seen_hevc_10 = true;
	}
	assert(seen_h264_main && seen_h264_high && seen_hevc_main && seen_hevc_10);

	VAEntrypoint eps[V4L2R_MAX_ENTRYPOINTS];
	int neps = 0;
	assert(g_vt.vaQueryConfigEntrypoints(&g_va, VAProfileH264High, eps, &neps) == VA_STATUS_SUCCESS);
	assert(neps == 1 && eps[0] == VAEntrypointEncSlice);
	assert(g_vt.vaQueryConfigEntrypoints(&g_va, VAProfileHEVCMain10, eps, &neps) == VA_STATUS_SUCCESS);
	assert(neps == 1 && eps[0] == VAEntrypointEncSlice);

	VAConfigAttrib attrs[] = {
		{ .type = VAConfigAttribRTFormat },
		{ .type = VAConfigAttribRateControl },
		{ .type = VAConfigAttribEncPackedHeaders },
		{ .type = VAConfigAttribEncMaxRefFrames },
		{ .type = VAConfigAttribEncQualityRange },
		{ .type = VAConfigAttribMaxPictureWidth },
		{ .type = VAConfigAttribMaxPictureHeight },
		{ .type = VAConfigAttribEncHEVCFeatures },
		{ .type = VAConfigAttribEncHEVCBlockSizes },
	};
	assert(g_vt.vaGetConfigAttributes(&g_va, VAProfileHEVCMain10,
					  VAEntrypointEncSlice, attrs,
					  (int)(sizeof(attrs) / sizeof(attrs[0]))) ==
	       VA_STATUS_SUCCESS);
	assert(attrs[0].value == VA_RT_FORMAT_YUV420_10);
	assert((attrs[1].value & (VA_RC_VBR | VA_RC_CBR | VA_RC_CQP | VA_RC_ICQ)) ==
	       (VA_RC_VBR | VA_RC_CBR | VA_RC_CQP | VA_RC_ICQ));
	assert(attrs[2].value == VA_ENC_PACKED_HEADER_NONE);
	assert(attrs[3].value == 1);
	assert(attrs[4].value == 2);
	assert(attrs[5].value == 4096 && attrs[6].value == 2304);
	{
		VAConfigAttribValEncHEVCFeatures f = { .value = attrs[7].value };
		VAConfigAttribValEncHEVCBlockSizes b = { .value = attrs[8].value };
		assert(f.bits.sao == VA_FEATURE_SUPPORTED);
		assert(f.bits.strong_intra_smoothing == VA_FEATURE_SUPPORTED);
		assert(f.bits.temporal_mvp == VA_FEATURE_NOT_SUPPORTED);
		assert(f.bits.cu_qp_delta == VA_FEATURE_NOT_SUPPORTED);
		assert(b.bits.log2_max_coding_tree_block_size_minus3 == 2);
		assert(b.bits.log2_min_luma_coding_block_size_minus3 == 0);
		assert(b.bits.max_max_transform_hierarchy_depth_inter == 1);
		assert(b.bits.max_max_transform_hierarchy_depth_intra == 0);
	}

	/* Surface attributes: 8-bit config offers NV12 only; 10-bit offers P010 only. */
	VAConfigID cfg8, cfg10;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   NULL, 0, &cfg8) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateConfig(&g_va, VAProfileHEVCMain10, VAEntrypointEncSlice,
				   NULL, 0, &cfg10) == VA_STATUS_SUCCESS);
	VASurfaceAttrib sa[8];
	unsigned int nsa = 8;
	assert(g_vt.vaQuerySurfaceAttributes(&g_va, cfg8, sa, &nsa) == VA_STATUS_SUCCESS);
	assert(sa[0].type == VASurfaceAttribPixelFormat && sa[0].value.value.i == VA_FOURCC_NV12);
	assert(sa[1].type == VASurfaceAttribMemoryType &&
	       (sa[1].value.value.i & VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2) &&
	       (sa[1].value.value.i & VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME));
	nsa = 8;
	assert(g_vt.vaQuerySurfaceAttributes(&g_va, cfg10, sa, &nsa) == VA_STATUS_SUCCESS);
	assert(sa[0].type == VASurfaceAttribPixelFormat && sa[0].value.value.i == VA_FOURCC_P010);

	assert(g_vt.vaDestroyConfig(&g_va, cfg8) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg10) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static VABufferID create_misc_buf(VAContextID ctx, VAEncMiscParameterType type,
				  const void *payload, size_t payload_size)
{
	size_t total = sizeof(VAEncMiscParameterBuffer) + payload_size;
	uint8_t *raw = calloc(1, total);
	assert(raw);
	VAEncMiscParameterBuffer *hdr = (VAEncMiscParameterBuffer *)raw;
	hdr->type = type;
	memcpy(hdr->data, payload, payload_size);
	VABufferID id = VA_INVALID_ID;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncMiscParameterBufferType,
				   (unsigned int)total, 1, raw, &id) ==
	       VA_STATUS_SUCCESS);
	free(raw);
	return id;
}

static void test_h264_vbr_lifecycle(void)
{
	init_ave_driver();

	VAConfigAttrib cfg_attrs[] = {
		{ .type = VAConfigAttribRTFormat, .value = VA_RT_FORMAT_YUV420 },
		{ .type = VAConfigAttribRateControl, .value = VA_RC_VBR },
	};
	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   cfg_attrs, 2, &cfg) == VA_STATUS_SUCCESS);

	VASurfaceID surf;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &surf, 1, NULL, 0) == VA_STATUS_SUCCESS);

	VAContextID ctx;
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, VA_PROGRESSIVE,
				    &surf, 1, &ctx) == VA_STATUS_SUCCESS);

	/* Start with a tiny coded buffer to exercise automatic growth! */
	VABufferID coded_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType,
				   16, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);

	/* Frame 0: IDR + Seq + Pic + Slice + RC + FrameRate + HRD + PackedHeader */
	fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360, 0x33, 0x88);

	VAEncSequenceParameterBufferH264 seq = {
		.level_idc = 41,
		.intra_period = 60,
		.intra_idr_period = 60,
		.bits_per_second = 6000000,
		.vui_parameters_present_flag = 1,
		.vui_fields.bits.timing_info_present_flag = 1,
		.num_units_in_tick = 1,
		.time_scale = 120,
	};
	VAEncPictureParameterBufferH264 pic = {
		.coded_buf = coded_id,
		.pic_init_qp = 26,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	VAEncSliceParameterBufferH264 sl = {
		.slice_type = 2,
	};
	VAEncMiscParameterRateControl rc = {
		.bits_per_second = 10000000,
		.target_percentage = 80,
		.min_qp = 18,
		.max_qp = 42,
	};
	VAEncMiscParameterFrameRate fr = {
		.framerate = (1u << 16) | 60u,
	};
	VAEncMiscParameterHRD hrd = {
		.buffer_size = 20000000,
	};
	VAEncPackedHeaderParameterBuffer ph = {
		.type = VAEncPackedHeaderSequence,
		.bit_length = 32,
	};
	uint8_t ph_data[4] = { 0, 0, 0, 1 };

	VABufferID bufs[7];
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSequenceParameterBufferType, sizeof(seq), 1, &seq, &bufs[0]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic), 1, &pic, &bufs[1]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSliceParameterBufferType, sizeof(sl), 1, &sl, &bufs[2]) == VA_STATUS_SUCCESS);
	bufs[3] = create_misc_buf(ctx, VAEncMiscParameterTypeRateControl, &rc, sizeof(rc));
	bufs[4] = create_misc_buf(ctx, VAEncMiscParameterTypeFrameRate, &fr, sizeof(fr));
	bufs[5] = create_misc_buf(ctx, VAEncMiscParameterTypeHRD, &hrd, sizeof(hrd));
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPackedHeaderParameterBufferType, sizeof(ph), 1, &ph, &bufs[6]) == VA_STATUS_SUCCESS);
	VABufferID ph_buf;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPackedHeaderDataBufferType, sizeof(ph_data), 1, ph_data, &ph_buf) == VA_STATUS_SUCCESS);

	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, 7) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &ph_buf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaSyncSurface(&g_va, surf) == VA_STATUS_SUCCESS);

	for (int i = 0; i < 7; i++)
		assert(g_vt.vaDestroyBuffer(&g_va, bufs[i]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, ph_buf) == VA_STATUS_SUCCESS);

	VACodedBufferSegment *seg = NULL;
	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	assert(seg && seg->next == NULL && seg->size == 23);
	const uint8_t *bs = seg->buf;
	/* Verify Annex-B SPS(0x67) + PPS(0x68) + IDR(0x65) + pixel samples */
	assert(bs[0] == 0 && bs[1] == 0 && bs[2] == 0 && bs[3] == 1 && bs[4] == 0x67);
	assert(bs[11] == 0x68 && bs[17] == 0x65);
	assert(bs[18] == 0 && bs[19] == 0x33 && bs[20] == 0x88);
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);

	assert(last_ctrl_snapshot.b_frames == 0);
	assert(last_ctrl_snapshot.header_mode == V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	assert(last_ctrl_snapshot.gop_size == 60);
	assert(last_ctrl_snapshot.h264_profile == V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	assert(last_ctrl_snapshot.h264_level == V4L2_MPEG_VIDEO_H264_LEVEL_4_1);
	assert(last_ctrl_snapshot.h264_min_qp == 18 && last_ctrl_snapshot.h264_max_qp == 42);
	assert(last_ctrl_snapshot.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	assert(last_ctrl_snapshot.bitrate == 8000000);
	assert(last_ctrl_snapshot.bitrate_peak == 10000000);
	assert(last_ctrl_snapshot.fps_num == 60 && last_ctrl_snapshot.fps_den == 1);

	/* Frame 1: P-frame */
	fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360, 0x55, 0x99);
	pic.pic_fields.bits.idr_pic_flag = 0;
	sl.slice_type = 0;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic), 1, &pic, &bufs[0]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSliceParameterBufferType, sizeof(sl), 1, &sl, &bufs[1]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, bufs[0]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, bufs[1]) == VA_STATUS_SUCCESS);

	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	bs = seg->buf;
	assert(seg->size == 10 && bs[4] == 0x41 && bs[5] == 1 && bs[6] == 0x55 && bs[7] == 0x99);
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);

	/* Frame 2: Forced IDR keyframe */
	fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360, 0x77, 0xaa);
	pic.pic_fields.bits.idr_pic_flag = 1;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic), 1, &pic, &bufs[0]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, bufs[0]) == VA_STATUS_SUCCESS);

	assert(last_ctrl_snapshot.force_keyframe_count == 1);
	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	bs = seg->buf;
	assert(seg->size == 23 && bs[17] == 0x65 && bs[18] == 2 && bs[19] == 0x77 && bs[20] == 0xaa);
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);

	/* Frame 3: Live mid-stream bitrate update (16M peak @ 75% -> 12M avg) */
	pic.pic_fields.bits.idr_pic_flag = 0;
	rc.bits_per_second = 16000000;
	rc.target_percentage = 75;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic), 1, &pic, &bufs[0]) == VA_STATUS_SUCCESS);
	bufs[1] = create_misc_buf(ctx, VAEncMiscParameterTypeRateControl, &rc, sizeof(rc));
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, bufs[0]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, bufs[1]) == VA_STATUS_SUCCESS);
	assert(last_ctrl_snapshot.bitrate == 12000000);

	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

/* Encode one H.264 frame on @ctx into a fresh coded buffer and return its
 * size; @extra are rendered after the picture parameters. */
static uint32_t encode_h264_frame(VAContextID ctx, VASurfaceID surf, bool idr,
				  VABufferID *extra, int nb_extra,
				  uint8_t *out, size_t out_size)
{
	VABufferID coded_id, pic_id;
	VACodedBufferSegment *seg = NULL;
	uint32_t size;

	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1,
				   NULL, &coded_id) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferH264 pic = {
		.coded_buf = coded_id,
		.pic_fields.bits.idr_pic_flag = idr,
	};
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
				   sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, extra, nb_extra) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &pic_id, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	size = seg->size;
	assert(size <= out_size);
	memcpy(out, seg->buf, size);
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	for (int i = 0; i < nb_extra; i++)
		assert(g_vt.vaDestroyBuffer(&g_va, extra[i]) == VA_STATUS_SUCCESS);
	return size;
}

/*
 * A low-delay client (remote desktop) asks for no periodic keyframes with
 * intra_period = intra_idr_period = 0, and for CBR without bit stuffing.
 * The session gets the longest GOP the control allows, and the filler the
 * encoder pads CBR frames with is dropped while stuffing is disabled.
 */
static void test_h264_open_gop_filler(void)
{
	init_ave_driver();
	inject_filler = true;

	VAConfigAttrib cfg_attrs[] = {
		{ .type = VAConfigAttribRTFormat, .value = VA_RT_FORMAT_YUV420 },
		{ .type = VAConfigAttribRateControl, .value = VA_RC_CBR },
	};
	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   cfg_attrs, 2, &cfg) == VA_STATUS_SUCCESS);
	VASurfaceID surf;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &surf, 1, NULL, 0) == VA_STATUS_SUCCESS);
	VAContextID ctx;
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, VA_PROGRESSIVE,
				    &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360, 0x33, 0x88);

	VAEncSequenceParameterBufferH264 seq = {
		.level_idc = 41,
		.intra_period = 0,
		.intra_idr_period = 0,
		.ip_period = 1,
		.bits_per_second = 6000000,
	};
	VAEncMiscParameterRateControl rc = {
		.bits_per_second = 6000000,
		.target_percentage = 100,
	};
	rc.rc_flags.bits.disable_bit_stuffing = 1;
	uint8_t bs[256];
	VABufferID extra[2];

	/* Frame 0: SPS + PPS + IDR, no filler. */
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSequenceParameterBufferType,
				   sizeof(seq), 1, &seq, &extra[0]) == VA_STATUS_SUCCESS);
	extra[1] = create_misc_buf(ctx, VAEncMiscParameterTypeRateControl, &rc, sizeof(rc));
	assert(encode_h264_frame(ctx, surf, true, extra, 2, bs, sizeof(bs)) == 23);
	assert(bs[17] == 0x65);
	assert(last_ctrl_snapshot.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	assert(last_ctrl_snapshot.gop_size == 65535);

	/* Frame 1: P slice, filler still dropped. */
	assert(encode_h264_frame(ctx, surf, false, NULL, 0, bs, sizeof(bs)) == 10);
	assert(bs[4] == 0x41);

	/* Frame 2: stuffing allowed again, the filler stays. */
	rc.rc_flags.bits.disable_bit_stuffing = 0;
	extra[0] = create_misc_buf(ctx, VAEncMiscParameterTypeRateControl, &rc, sizeof(rc));
	assert(encode_h264_frame(ctx, surf, false, extra, 1, bs, sizeof(bs)) == 19);
	assert(bs[4] == 0x41 && bs[14] == 0x0c && bs[18] == 0x80);

	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static void test_hevc_main_cqp(void)
{
	init_ave_driver();

	VAConfigAttrib cfg_attrs[] = {
		{ .type = VAConfigAttribRTFormat, .value = VA_RT_FORMAT_YUV420 },
		{ .type = VAConfigAttribRateControl, .value = VA_RC_CQP },
	};
	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileHEVCMain, VAEntrypointEncSlice,
				   cfg_attrs, 2, &cfg) == VA_STATUS_SUCCESS);

	VASurfaceID surf;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &surf, 1, NULL, 0) == VA_STATUS_SUCCESS);
	fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360, 0x22, 0x66);

	VAContextID ctx;
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	VABufferID coded_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);

	VAEncSequenceParameterBufferHEVC seq = {
		.general_level_idc = 123,
		.intra_idr_period = 120,
		.vui_parameters_present_flag = 1,
		.vui_fields.bits.vui_timing_info_present_flag = 1,
		.vui_num_units_in_tick = 1,
		.vui_time_scale = 60,
	};
	VAEncPictureParameterBufferHEVC pic = {
		.coded_buf = coded_id,
		.pic_init_qp = 24,
		.nal_unit_type = 19,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	VAEncMiscParameterBufferQualityLevel ql = {
		.quality_level = 2,
	};

	VABufferID bufs[3];
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSequenceParameterBufferType, sizeof(seq), 1, &seq, &bufs[0]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic), 1, &pic, &bufs[1]) == VA_STATUS_SUCCESS);
	bufs[2] = create_misc_buf(ctx, VAEncMiscParameterTypeQualityLevel, &ql, sizeof(ql));

	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, 3) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);

	VACodedBufferSegment *seg = NULL;
	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	const uint8_t *bs = seg->buf;
	/* VPS(0x40), SPS(0x42), PPS(0x44), IDR(0x26) */
	assert(seg->size == 32 && bs[4] == 0x40 && bs[11] == 0x42 && bs[18] == 0x44 && bs[25] == 0x26);
	assert(bs[27] == 0 && bs[28] == 0x22 && bs[29] == 0x66);
	assert(bs[30] == 68 && bs[31] == 1); /* QP 24 -> ave_cq_qp[68] = 24, prioritize_speed = 1 */
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);

	assert(last_ctrl_snapshot.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ);
	assert(last_ctrl_snapshot.constant_quality == 68);
	assert(last_ctrl_snapshot.prioritize_speed == 1);
	assert(last_ctrl_snapshot.hevc_profile == V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	assert(last_ctrl_snapshot.hevc_level == V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1);
	assert(last_capture_pixfmt == V4L2_PIX_FMT_HEVC);

	for (int i = 0; i < 3; i++)
		assert(g_vt.vaDestroyBuffer(&g_va, bufs[i]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static void test_hevc_main10_p010(void)
{
	init_ave_driver();

	VAConfigAttrib cfg_attrs[] = {
		{ .type = VAConfigAttribRTFormat, .value = VA_RT_FORMAT_YUV420_10 },
		{ .type = VAConfigAttribRateControl, .value = VA_RC_CBR },
	};
	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileHEVCMain10, VAEntrypointEncSlice,
				   cfg_attrs, 2, &cfg) == VA_STATUS_SUCCESS);

	VASurfaceAttrib sa = {
		.type = VASurfaceAttribPixelFormat,
		.flags = VA_SURFACE_ATTRIB_SETTABLE,
		.value.type = VAGenericValueTypeInteger,
		.value.value.i = VA_FOURCC_P010,
	};
	VASurfaceID surf;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420_10, 640, 360,
				      &surf, 1, &sa, 1) == VA_STATUS_SUCCESS);

	/* Write 10-bit P010 directly via vaDeriveImage (encoder-backed surface!). */
	VAImage img;
	void *ptr = NULL;
	assert(g_vt.vaDeriveImage(&g_va, surf, &img) == VA_STATUS_SUCCESS);
	assert(img.format.fourcc == VA_FOURCC_P010);
	assert(img.pitches[0] == 1280 && img.offsets[1] == 1280 * 360);
	assert(g_vt.vaMapBuffer(&g_va, img.buf, &ptr) == VA_STATUS_SUCCESS);
	uint8_t *p = ptr;
	memset(p + img.offsets[0], 0xc4, (size_t)img.pitches[0] * 360);
	memset(p + img.offsets[1], 0x7b, (size_t)img.pitches[1] * 180);
	assert(g_vt.vaUnmapBuffer(&g_va, img.buf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyImage(&g_va, img.image_id) == VA_STATUS_SUCCESS);

	VAContextID ctx;
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	VABufferID coded_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);

	VAEncPictureParameterBufferHEVC pic = {
		.coded_buf = coded_id,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	VABufferID pic_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);

	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &pic_id, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);

	assert(last_output_pixfmt == V4L2_PIX_FMT_P010);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	assert(last_ctrl_snapshot.hevc_profile == V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10);
	assert(last_ctrl_snapshot.bitrate_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);

	VACodedBufferSegment *seg = NULL;
	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	const uint8_t *bs = seg->buf;
	assert(bs[6] == V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10);
	assert(bs[28] == 0xc4 && bs[29] == 0x7b);
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);

	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static void run_one_h264_frame(VAContextID ctx, VASurfaceID surf,
			       uint8_t expect_y, uint8_t expect_uv)
{
	VABufferID coded_id, pic_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferH264 pic = {
		.coded_buf = coded_id,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &pic_id, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);

	VACodedBufferSegment *seg = NULL;
	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	const uint8_t *bs = seg->buf;
	assert(bs[17] == 0x65 && bs[19] == expect_y && bs[20] == expect_uv);
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);

	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
}

static void test_dmabuf_import(void)
{
	init_ave_driver();

	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264Main, VAEntrypointEncSlice,
				   NULL, 0, &cfg) == VA_STATUS_SUCCESS);

	/* (a) DRM_PRIME_2 composed 1-layer aligned NV12 -> zero-copy DMABUF */
	uint32_t w = 640, h = 360, stride = 640;
	size_t sz = (size_t)stride * ALIGN_UP(h, 16u) * 3u / 2u;
	int db_fd = create_mock_dmabuf(sz, NULL);
	uint8_t *db_ptr = mock_dmabuf_ptr(db_fd, NULL);
	memset(db_ptr, 0x11, (size_t)stride * h);
	memset(db_ptr + (size_t)stride * h, 0x22, (size_t)stride * (h / 2));

	VADRMPRIMESurfaceDescriptor desc = {
		.fourcc = VA_FOURCC_NV12,
		.width = w,
		.height = h,
		.num_objects = 1,
		.objects = { { .fd = db_fd, .size = (uint32_t)sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12,
			.num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, stride * h },
			.pitch = { stride, stride },
		} },
	};
	VASurfaceAttrib sa[2] = {
		{ .type = VASurfaceAttribMemoryType,
		  .flags = VA_SURFACE_ATTRIB_SETTABLE,
		  .value = { .type = VAGenericValueTypeInteger,
			     .value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 } },
		{ .type = VASurfaceAttribExternalBufferDescriptor,
		  .flags = VA_SURFACE_ATTRIB_SETTABLE,
		  .value = { .type = VAGenericValueTypePointer,
			     .value.p = &desc } },
	};
	VASurfaceID s1;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s1, 1, sa, 2) == VA_STATUS_SUCCESS);
	/* Closing caller's fd must not affect the imported surface (dup'd). */
	assert(close(db_fd) == 0);

	VAContextID ctx;
	assert(g_vt.vaCreateContext(&g_va, cfg, (int)w, (int)h, 0, &s1, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s1, 0x11, 0x22);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	assert(last_dmabuf_data_offset == 0);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s1, 1) == VA_STATUS_SUCCESS);

	/* (b) DRM_PRIME_2 separate 2-layer with non-zero 64B-aligned y_offset */
	uint32_t y_off = 128;
	int db_fd2 = create_mock_dmabuf(y_off + sz, NULL);
	uint8_t *db_ptr2 = mock_dmabuf_ptr(db_fd2, NULL);
	memset(db_ptr2 + y_off, 0x44, (size_t)stride * h);
	memset(db_ptr2 + y_off + (size_t)stride * h, 0x55, (size_t)stride * (h / 2));

	VADRMPRIMESurfaceDescriptor desc2 = {
		.fourcc = VA_FOURCC_NV12,
		.width = w,
		.height = h,
		.num_objects = 1,
		.objects = { { .fd = db_fd2, .size = (uint32_t)(y_off + sz),
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 2,
		.layers = {
			{ .drm_format = DRM_FORMAT_R8, .num_planes = 1,
			  .object_index = { 0 }, .offset = { y_off }, .pitch = { stride } },
			{ .drm_format = DRM_FORMAT_GR88, .num_planes = 1,
			  .object_index = { 0 }, .offset = { y_off + stride * h }, .pitch = { stride } },
		},
	};
	sa[1].value.value.p = &desc2;
	VASurfaceID s2;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s2, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(db_fd2) == 0);

	assert(g_vt.vaCreateContext(&g_va, cfg, (int)w, (int)h, 0, &s2, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s2, 0x44, 0x55);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	assert(last_dmabuf_data_offset == y_off);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s2, 1) == VA_STATUS_SUCCESS);

	/* (c) DRM_PRIME (VASurfaceAttribExternalBuffers) zero-copy + export roundtrip */
	int db_fd3 = create_mock_dmabuf(sz, NULL);
	uint8_t *db_ptr3 = mock_dmabuf_ptr(db_fd3, NULL);
	memset(db_ptr3, 0x61, (size_t)stride * h);
	memset(db_ptr3 + (size_t)stride * h, 0x72, (size_t)stride * (h / 2));
	uintptr_t ext_bufs[1] = { (uintptr_t)db_fd3 };
	VASurfaceAttribExternalBuffers ext = {
		.pixel_format = VA_FOURCC_NV12,
		.width = w,
		.height = h,
		.data_size = (uint32_t)sz,
		.num_planes = 2,
		.pitches = { stride, stride },
		.offsets = { 0, stride * h },
		.buffers = ext_bufs,
		.num_buffers = 1,
	};
	sa[0].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME;
	sa[1].value.value.p = &ext;
	VASurfaceID s3;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s3, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(db_fd3) == 0);

	VADRMPRIMESurfaceDescriptor exp_desc;
	assert(g_vt.vaExportSurfaceHandle(&g_va, s3, VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2,
					  VA_EXPORT_SURFACE_READ_ONLY, &exp_desc) == VA_STATUS_SUCCESS);
	assert(exp_desc.num_objects == 1 && exp_desc.layers[0].offset[1] == stride * h);
	assert(close(exp_desc.objects[0].fd) == 0);

	assert(g_vt.vaCreateContext(&g_va, cfg, (int)w, (int)h, 0, &s3, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s3, 0x61, 0x72);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s3, 1) == VA_STATUS_SUCCESS);

	/* (d) Non-AVE layout (padded UV offset = stride * 368 != stride * 360) ->
	 * automatic MMAP fallback with exact pixel fidelity! */
	uint32_t padded_uv_off = stride * 368;
	size_t padded_sz = padded_uv_off + (size_t)stride * (h / 2);
	int db_fd4 = create_mock_dmabuf(padded_sz, NULL);
	uint8_t *db_ptr4 = mock_dmabuf_ptr(db_fd4, NULL);
	memset(db_ptr4, 0x91, (size_t)stride * h);
	memset(db_ptr4 + padded_uv_off, 0xa2, (size_t)stride * (h / 2));

	VADRMPRIMESurfaceDescriptor desc4 = {
		.fourcc = VA_FOURCC_NV12,
		.width = w,
		.height = h,
		.num_objects = 1,
		.objects = { { .fd = db_fd4, .size = (uint32_t)padded_sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12,
			.num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, padded_uv_off },
			.pitch = { stride, stride },
		} },
	};
	sa[0].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2;
	sa[1].value.value.p = &desc4;
	VASurfaceID s4;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s4, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(db_fd4) == 0);

	assert(g_vt.vaCreateContext(&g_va, cfg, (int)w, (int)h, 0, &s4, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s4, 0x91, 0xa2);
	assert(last_output_memory == V4L2_MEMORY_MMAP);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s4, 1) == VA_STATUS_SUCCESS);

	/* (e) Separate 2-fd DRM_PRIME_2 import -> automatic MMAP fallback! */
	int fd_y = create_mock_dmabuf((size_t)stride * h, NULL);
	int fd_uv = create_mock_dmabuf((size_t)stride * (h / 2), NULL);
	memset(mock_dmabuf_ptr(fd_y, NULL), 0xb3, (size_t)stride * h);
	memset(mock_dmabuf_ptr(fd_uv, NULL), 0xc4, (size_t)stride * (h / 2));
	VADRMPRIMESurfaceDescriptor desc5 = {
		.fourcc = VA_FOURCC_NV12,
		.width = w,
		.height = h,
		.num_objects = 2,
		.objects = {
			{ .fd = fd_y, .size = stride * h, .drm_format_modifier = DRM_FORMAT_MOD_LINEAR },
			{ .fd = fd_uv, .size = stride * (h / 2), .drm_format_modifier = DRM_FORMAT_MOD_LINEAR },
		},
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12,
			.num_planes = 2,
			.object_index = { 0, 1 },
			.offset = { 0, 0 },
			.pitch = { stride, stride },
		} },
	};
	sa[1].value.value.p = &desc5;
	VASurfaceID s5;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s5, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(fd_y) == 0 && close(fd_uv) == 0);

	assert(g_vt.vaCreateContext(&g_va, cfg, (int)w, (int)h, 0, &s5, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s5, 0xb3, 0xc4);
	assert(last_output_memory == V4L2_MEMORY_MMAP);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s5, 1) == VA_STATUS_SUCCESS);

	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static void test_multi_ave_failover(void)
{
	init_ave_driver();

	/* Simulate ave0 saturated at AVE_MAX_SESSIONS = 2 -> must fail over to ave1. */
	engine_sessions[0] = 2;

	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264Main, VAEntrypointEncSlice,
				   NULL, 0, &cfg) == VA_STATUS_SUCCESS);
	VASurfaceID surf;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &surf, 1, NULL, 0) == VA_STATUS_SUCCESS);
	fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360, 0xd1, 0xe2);

	VAContextID ctx;
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, surf, 0xd1, 0xe2);
	assert(last_engine_used == 1);

	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);

	engine_sessions[0] = 0;
	term_ave_driver();
	assert_no_leaks();
}

static VAContextID spread_create(VAConfigID cfg, VASurfaceID *surf)
{
	VAContextID ctx;

	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, surf, 1, &ctx) ==
	       VA_STATUS_SUCCESS);
	return ctx;
}

static void test_multi_ave_spread(void)
{
	init_ave_driver();
	struct v4l2r_driver *drv = v4l2r_driver(&g_va);

	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264Main, VAEntrypointEncSlice,
				   NULL, 0, &cfg) == VA_STATUS_SUCCESS);
	VASurfaceID surf[2];
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      surf, 2, NULL, 0) == VA_STATUS_SUCCESS);
	fill_surface_putimage(surf[0], VA_FOURCC_NV12, 640, 360, 0xd1, 0xe2);
	fill_surface_putimage(surf[1], VA_FOURCC_NV12, 640, 360, 0xa3, 0xb4);

	/* A lone session keeps the first capable node. */
	VAContextID a = spread_create(cfg, &surf[0]);
	run_one_h264_frame(a, surf[0], 0xd1, 0xe2);
	assert(last_engine_used == 0);

	/* A concurrent session goes to the idle second node. */
	VAContextID b = spread_create(cfg, &surf[1]);
	run_one_h264_frame(b, surf[1], 0xa3, 0xb4);
	assert(last_engine_used == 1);
	assert(drv->encoders[0].sessions == 1 && drv->encoders[1].sessions == 1);

	/* Closing one frees its node for the next session. */
	assert(g_vt.vaDestroyContext(&g_va, a) == VA_STATUS_SUCCESS);
	assert(drv->encoders[0].sessions == 0);
	VAContextID c = spread_create(cfg, &surf[0]);
	run_one_h264_frame(c, surf[0], 0xd1, 0xe2);
	assert(last_engine_used == 0);
	assert(g_vt.vaDestroyContext(&g_va, b) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, c) == VA_STATUS_SUCCESS);
	assert(drv->encoders[0].sessions == 0 && drv->encoders[1].sessions == 0);

	/* A node that fails to open is skipped: both sessions share ave0. */
	open_fail_engine[1] = true;
	a = spread_create(cfg, &surf[0]);
	b = spread_create(cfg, &surf[1]);
	assert(drv->encoders[0].sessions == 2 && drv->encoders[1].sessions == 0);
	run_one_h264_frame(b, surf[1], 0xa3, 0xb4);
	assert(last_engine_used == 0);
	assert(g_vt.vaDestroyContext(&g_va, a) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, b) == VA_STATUS_SUCCESS);

	/* With no node that opens, CreateContext fails cleanly. */
	open_fail_engine[0] = true;
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, surf, 1, &a) ==
	       VA_STATUS_ERROR_OPERATION_FAILED);
	open_fail_engine[0] = false;
	open_fail_engine[1] = false;
	assert(drv->encoders[0].sessions == 0 && drv->encoders[1].sessions == 0);

	assert(g_vt.vaDestroySurfaces(&g_va, surf, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static void queue_h264_frame(VAContextID ctx, VASurfaceID surf,
			     VABufferID coded_id, VABufferID *pic_id)
{
	VAEncPictureParameterBufferH264 pic = {
		.coded_buf = coded_id,
		.pic_fields.bits.idr_pic_flag = 1,
	};

	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
				   sizeof(pic), 1, &pic, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, pic_id, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
}

static void check_coded(VABufferID coded_id, uint8_t y, uint8_t uv)
{
	VACodedBufferSegment *seg = NULL;

	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	const uint8_t *bs = seg->buf;
	assert(seg->size > 20 && bs[17] == 0x65 && bs[19] == y && bs[20] == uv);
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
}

/* Two contexts driven from one thread, as a 4:4:4 Dual420 client does:
 * EndPicture returns with the frame on the engine, so the second
 * context's frame is queued before the first one is collected. */
static void test_async_two_sessions(void)
{
	init_ave_driver();

	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264Main, VAEntrypointEncSlice,
				   NULL, 0, &cfg) == VA_STATUS_SUCCESS);
	VASurfaceID surf[2];
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      surf, 2, NULL, 0) == VA_STATUS_SUCCESS);
	fill_surface_putimage(surf[0], VA_FOURCC_NV12, 640, 360, 0xd1, 0xe2);
	fill_surface_putimage(surf[1], VA_FOURCC_NV12, 640, 360, 0xa3, 0xb4);

	VAContextID a = spread_create(cfg, &surf[0]);
	VAContextID b = spread_create(cfg, &surf[1]);
	VABufferID ca, cb, pa, pb;
	assert(g_vt.vaCreateBuffer(&g_va, a, VAEncCodedBufferType, 65536, 1, NULL, &ca) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, b, VAEncCodedBufferType, 65536, 1, NULL, &cb) == VA_STATUS_SUCCESS);

	for (int frame = 0; frame < 3; frame++) {
		queue_h264_frame(a, surf[0], ca, &pa);
		queue_h264_frame(b, surf[1], cb, &pb);
		assert(frames_in_flight == 2);

		/* SyncSurface collects a frame, MapBuffer the other. */
		assert(g_vt.vaSyncSurface(&g_va, surf[0]) == VA_STATUS_SUCCESS);
		assert(frames_in_flight == 1);
		check_coded(ca, 0xd1, 0xe2);
		check_coded(cb, 0xa3, 0xb4);
		assert(frames_in_flight == 0);
		assert(g_vt.vaDestroyBuffer(&g_va, pa) == VA_STATUS_SUCCESS);
		assert(g_vt.vaDestroyBuffer(&g_va, pb) == VA_STATUS_SUCCESS);
	}

	/* The next BeginPicture, a status query and writing the source each
	 * collect a queued frame first. */
	queue_h264_frame(a, surf[0], ca, &pa);
	assert(frames_in_flight == 1);
	assert(g_vt.vaDestroyBuffer(&g_va, pa) == VA_STATUS_SUCCESS);
	queue_h264_frame(a, surf[0], ca, &pa);
	assert(frames_in_flight == 1);
	VASurfaceStatus st;
	assert(g_vt.vaQuerySurfaceStatus(&g_va, surf[0], &st) == VA_STATUS_SUCCESS);
	assert(st == VASurfaceReady && frames_in_flight == 0);
	assert(g_vt.vaDestroyBuffer(&g_va, pa) == VA_STATUS_SUCCESS);
	queue_h264_frame(b, surf[1], cb, &pb);
	fill_surface_putimage(surf[1], VA_FOURCC_NV12, 640, 360, 0x55, 0x66);
	assert(frames_in_flight == 0);
	check_coded(cb, 0xa3, 0xb4);
	assert(g_vt.vaDestroyBuffer(&g_va, pb) == VA_STATUS_SUCCESS);

	/* Two contexts may read one source at once: neither waits for the
	 * other, and SyncSurface on the source collects both. */
	queue_h264_frame(a, surf[1], ca, &pa);
	queue_h264_frame(b, surf[1], cb, &pb);
	assert(frames_in_flight == 2);
	assert(g_vt.vaSyncSurface(&g_va, surf[1]) == VA_STATUS_SUCCESS);
	assert(frames_in_flight == 0);
	check_coded(ca, 0x55, 0x66);
	check_coded(cb, 0x55, 0x66);
	assert(g_vt.vaDestroyBuffer(&g_va, pa) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pb) == VA_STATUS_SUCCESS);

	/* A coded buffer destroyed with its frame queued: a new buffer that
	 * reuses its ID must not receive that frame. */
	VABufferID doomed = cb;
	queue_h264_frame(b, surf[1], doomed, &pb);
	assert(g_vt.vaDestroyBuffer(&g_va, doomed) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, b, VAEncCodedBufferType, 65536, 1, NULL, &cb) == VA_STATUS_SUCCESS);
	assert(cb == doomed);	/* handles reuse the lowest free slot */
	assert(g_vt.vaQuerySurfaceStatus(&g_va, surf[1], &st) == VA_STATUS_SUCCESS);
	assert(frames_in_flight == 0);
	VACodedBufferSegment *fresh = NULL;
	assert(g_vt.vaMapBuffer(&g_va, cb, (void **)&fresh) == VA_STATUS_SUCCESS);
	assert(fresh->size == 0);
	assert(g_vt.vaUnmapBuffer(&g_va, cb) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pb) == VA_STATUS_SUCCESS);

	/* Destroying a context drops a frame nobody collected. */
	queue_h264_frame(b, surf[1], cb, &pb);
	assert(g_vt.vaDestroyContext(&g_va, b) == VA_STATUS_SUCCESS);
	assert(g_vt.vaSyncSurface(&g_va, surf[1]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pb) == VA_STATUS_SUCCESS);

	assert(g_vt.vaDestroyBuffer(&g_va, ca) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, cb) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, a) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, surf, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static void test_error_paths(void)
{
	init_ave_driver();

	/* 1. Unsupported RC mode */
	VAConfigAttrib bad_rc = {
		.type = VAConfigAttribRateControl,
		.value = VA_RC_AVBR,
	};
	VAConfigID cfg = VA_INVALID_ID;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   &bad_rc, 1, &cfg) == VA_STATUS_ERROR_ATTR_NOT_SUPPORTED);

	/* 2. Unsupported memory type on surface creation */
	VASurfaceAttrib bad_mem = {
		.type = VASurfaceAttribMemoryType,
		.flags = VA_SURFACE_ATTRIB_SETTABLE,
		.value = { .type = VAGenericValueTypeInteger,
			   .value.i = VA_SURFACE_ATTRIB_MEM_TYPE_USER_PTR },
	};
	VASurfaceID bad_surf = VA_INVALID_ID;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &bad_surf, 1, &bad_mem, 1) ==
	       VA_STATUS_ERROR_UNSUPPORTED_MEMORY_TYPE);

	/* 3. Out-of-range dimensions */
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   NULL, 0, &cfg) == VA_STATUS_SUCCESS);
	VAContextID ctx = VA_INVALID_ID;
	assert(g_vt.vaCreateContext(&g_va, cfg, 160, 120, 0, NULL, 0, &ctx) ==
	       VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED);
	assert(g_vt.vaCreateContext(&g_va, cfg, 8192, 4320, 0, NULL, 0, &ctx) ==
	       VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED);

	/* 4. NV12 surface passed into HEVC Main10 encoder -> format mismatch */
	VAConfigID cfg10;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileHEVCMain10, VAEntrypointEncSlice,
				   NULL, 0, &cfg10) == VA_STATUS_SUCCESS);
	VAContextID ctx10;
	assert(g_vt.vaCreateContext(&g_va, cfg10, 640, 360, 0, NULL, 0, &ctx10) == VA_STATUS_SUCCESS);
	VASurfaceID nv12_surf;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &nv12_surf, 1, NULL, 0) == VA_STATUS_SUCCESS);
	VABufferID coded10, pic10_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx10, VAEncCodedBufferType, 4096, 1, NULL, &coded10) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferHEVC pic10 = { .coded_buf = coded10 };
	assert(g_vt.vaCreateBuffer(&g_va, ctx10, VAEncPictureParameterBufferType, sizeof(pic10), 1, &pic10, &pic10_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx10, nv12_surf) == VA_STATUS_SUCCESS);
	/* Surface must report BUSY while BeginPicture is active! */
	assert(g_vt.vaDestroySurfaces(&g_va, &nv12_surf, 1) == VA_STATUS_ERROR_SURFACE_BUSY);
	assert(g_vt.vaRenderPicture(&g_va, ctx10, &pic10_id, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx10) == VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);

	/* 5. EndPicture without PicParam -> INVALID_PARAMETER */
	assert(g_vt.vaBeginPicture(&g_va, ctx10, nv12_surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx10) == VA_STATUS_ERROR_INVALID_PARAMETER);

	/* 6. Foreign coded_buf + destroyed coded_buf before EndPicture (no UAF!) */
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, NULL, 0, &ctx) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferH264 foreign_pic = { .coded_buf = coded10 };
	VABufferID foreign_pic_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(foreign_pic), 1, &foreign_pic, &foreign_pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, nv12_surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &foreign_pic_id, 1) == VA_STATUS_ERROR_INVALID_BUFFER);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_ERROR_INVALID_BUFFER);
	assert(g_vt.vaDestroyBuffer(&g_va, foreign_pic_id) == VA_STATUS_SUCCESS);

	VABufferID doomed_coded, doomed_pic_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 4096, 1, NULL, &doomed_coded) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferH264 doomed_pic = { .coded_buf = doomed_coded };
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(doomed_pic), 1, &doomed_pic, &doomed_pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, nv12_surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &doomed_pic_id, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, doomed_coded) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_ERROR_INVALID_BUFFER);
	assert(g_vt.vaDestroyBuffer(&g_va, doomed_pic_id) == VA_STATUS_SUCCESS);

	/* 7. QBUF EIO -> session fails cleanly, subsequent BeginPicture fails */
	fill_surface_putimage(nv12_surf, VA_FOURCC_NV12, 640, 360, 0x10, 0x20);
	VABufferID cbuf, pbuf;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 4096, 1, NULL, &cbuf) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferH264 p = { .coded_buf = cbuf };
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(p), 1, &p, &pbuf) == VA_STATUS_SUCCESS);
	inject_qbuf_errno = EIO;
	assert(g_vt.vaBeginPicture(&g_va, ctx, nv12_surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &pbuf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_ERROR_OPERATION_FAILED);
	inject_qbuf_errno = 0;
	assert(g_vt.vaBeginPicture(&g_va, ctx, nv12_surf) == VA_STATUS_ERROR_OPERATION_FAILED);
	assert(g_vt.vaDestroyBuffer(&g_va, pbuf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, cbuf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	/* 8. V4L2_BUF_FLAG_ERROR on CAPTURE dequeue */
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, NULL, 0, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 4096, 1, NULL, &cbuf) == VA_STATUS_SUCCESS);
	p.coded_buf = cbuf;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(p), 1, &p, &pbuf) == VA_STATUS_SUCCESS);
	inject_cap_error_flag = true;
	assert(g_vt.vaBeginPicture(&g_va, ctx, nv12_surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &pbuf, 1) == VA_STATUS_SUCCESS);
	/* EndPicture only queues the frame; the error shows when the coded
	 * buffer is collected, and the session is then dead. */
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	void *seg8;
	assert(g_vt.vaMapBuffer(&g_va, cbuf, &seg8) == VA_STATUS_ERROR_OPERATION_FAILED);
	assert(g_vt.vaBeginPicture(&g_va, ctx, nv12_surf) == VA_STATUS_ERROR_OPERATION_FAILED);
	inject_cap_error_flag = false;
	assert(g_vt.vaDestroyBuffer(&g_va, pbuf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, cbuf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	/* 9. Poll timeout -> clean failure with fast clock */
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, NULL, 0, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 4096, 1, NULL, &cbuf) == VA_STATUS_SUCCESS);
	p.coded_buf = cbuf;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(p), 1, &p, &pbuf) == VA_STATUS_SUCCESS);
	fast_clock = true;
	inject_poll_timeout = true;
	assert(g_vt.vaBeginPicture(&g_va, ctx, nv12_surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &pbuf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaSyncSurface(&g_va, nv12_surf) == VA_STATUS_ERROR_OPERATION_FAILED);
	inject_poll_timeout = false;
	fast_clock = false;

	assert(g_vt.vaDestroyBuffer(&g_va, pbuf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, cbuf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pic10_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded10) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx10) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &nv12_surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg10) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static void test_1080p_crop(void)
{
	init_ave_driver();

	VAConfigID cfg_h264, cfg_hevc;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   NULL, 0, &cfg_h264) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateConfig(&g_va, VAProfileHEVCMain, VAEntrypointEncSlice,
				   NULL, 0, &cfg_hevc) == VA_STATUS_SUCCESS);

	/* 1. H.264 1920x1088 MB-aligned context cropped to 1920x1080 on a
	 *    1920x1080 imported DMA-BUF -> visible 1920x1080 zero-copy! */
	uint32_t w = 1920, h = 1080, stride = 1920;
	size_t sz = (size_t)stride * ALIGN_UP(h, 16u) * 3u / 2u;
	int db_fd = create_mock_dmabuf(sz, NULL);
	uint8_t *db_ptr = mock_dmabuf_ptr(db_fd, NULL);
	memset(db_ptr, 0x3a, (size_t)stride * h);
	memset(db_ptr + (size_t)stride * h, 0x7c, (size_t)stride * (h / 2));

	VADRMPRIMESurfaceDescriptor desc = {
		.fourcc = VA_FOURCC_NV12,
		.width = w,
		.height = h,
		.num_objects = 1,
		.objects = { { .fd = db_fd, .size = (uint32_t)sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12,
			.num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, stride * h },
			.pitch = { stride, stride },
		} },
	};
	VASurfaceAttrib sa[2] = {
		{ .type = VASurfaceAttribMemoryType,
		  .flags = VA_SURFACE_ATTRIB_SETTABLE,
		  .value = { .type = VAGenericValueTypeInteger,
			     .value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 } },
		{ .type = VASurfaceAttribExternalBufferDescriptor,
		  .flags = VA_SURFACE_ATTRIB_SETTABLE,
		  .value = { .type = VAGenericValueTypePointer,
			     .value.p = &desc } },
	};
	VASurfaceID s_tight;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h,
				      &s_tight, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(db_fd) == 0);

	VAContextID ctx;
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, 1920, 1088, 0,
				    &s_tight, 1, &ctx) == VA_STATUS_SUCCESS);
	VABufferID coded_id, seq_id, pic_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1,
				   NULL, &coded_id) == VA_STATUS_SUCCESS);
	VAEncSequenceParameterBufferH264 seq = {
		.picture_width_in_mbs = 120,
		.picture_height_in_mbs = 68,
		.seq_fields.bits.frame_mbs_only_flag = 1,
		.frame_cropping_flag = 1,
		.frame_crop_bottom_offset = 4, /* 1088 - 2*(2-1)*4 = 1080 */
	};
	VAEncPictureParameterBufferH264 pic = {
		.coded_buf = coded_id,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSequenceParameterBufferType,
				   sizeof(seq), 1, &seq, &seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
				   sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);
	VABufferID bufs[2] = { seq_id, pic_id };
	assert(g_vt.vaBeginPicture(&g_va, ctx, s_tight) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);

	assert(last_output_width == 1920 && last_output_height == 1080);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	VACodedBufferSegment *seg = NULL;
	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	const uint8_t *bs = seg->buf;
	assert(bs[17] == 0x65 && bs[19] == 0x3a && bs[20] == 0x7c);
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);

	assert(g_vt.vaDestroyBuffer(&g_va, seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s_tight, 1) == VA_STATUS_SUCCESS);

	/* 2. H.264 1920x1088 context cropped to 1920x1080 on an AVD-style
	 *    1920x1088 padded surface (off1 = stride * 1088) -> MMAP copy with
	 *    exact visible 1920x1080 chroma placement (no corrupt UV). */
	size_t avd_sz = (size_t)stride * 1088u * 3u / 2u;
	int avd_fd = create_mock_dmabuf(avd_sz, NULL);
	uint8_t *avd_ptr = mock_dmabuf_ptr(avd_fd, NULL);
	memset(avd_ptr, 0x4b, (size_t)stride * 1080u);
	memset(avd_ptr + (size_t)stride * 1080u, 0xee, (size_t)stride * 8u); /* uninit pad */
	memset(avd_ptr + (size_t)stride * 1088u, 0x8d, (size_t)stride * 540u);

	VADRMPRIMESurfaceDescriptor avd_desc = {
		.fourcc = VA_FOURCC_NV12,
		.width = 1920,
		.height = 1088,
		.num_objects = 1,
		.objects = { { .fd = avd_fd, .size = (uint32_t)avd_sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12,
			.num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, stride * 1088u },
			.pitch = { stride, stride },
		} },
	};
	sa[1].value.value.p = &avd_desc;
	VASurfaceID s_avd;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 1920, 1080,
				      &s_avd, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(avd_fd) == 0);

	assert(g_vt.vaCreateContext(&g_va, cfg_h264, 1920, 1088, 0,
				    &s_avd, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1,
				   NULL, &coded_id) == VA_STATUS_SUCCESS);
	pic.coded_buf = coded_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSequenceParameterBufferType,
				   sizeof(seq), 1, &seq, &seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
				   sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);
	bufs[0] = seq_id;
	bufs[1] = pic_id;
	assert(g_vt.vaBeginPicture(&g_va, ctx, s_avd) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);

	assert(last_output_width == 1920 && last_output_height == 1080);
	assert(last_output_memory == V4L2_MEMORY_MMAP);
	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	bs = seg->buf;
	/* Must sample UV 0x8d (NOT 0xee from the 1080..1088 luma pad!). */
	assert(bs[17] == 0x65 && bs[19] == 0x4b && bs[20] == 0x8d);
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);

	/* 3. Invalid out-of-bounds H.264 crop is rejected at RenderPicture. */
	VAEncSequenceParameterBufferH264 bad_seq = seq;
	bad_seq.frame_crop_bottom_offset = 600;
	VABufferID bad_seq_id;
	VAContextID ctx_bad;
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, 1920, 1088, 0, NULL, 0, &ctx_bad) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx_bad, VAEncSequenceParameterBufferType,
				   sizeof(bad_seq), 1, &bad_seq, &bad_seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx_bad, s_avd) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx_bad, &bad_seq_id, 1) == VA_STATUS_ERROR_INVALID_BUFFER);
	assert(g_vt.vaEndPicture(&g_va, ctx_bad) == VA_STATUS_ERROR_INVALID_BUFFER);
	assert(g_vt.vaDestroyBuffer(&g_va, bad_seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx_bad) == VA_STATUS_SUCCESS);

	assert(g_vt.vaDestroyBuffer(&g_va, seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s_avd, 1) == VA_STATUS_SUCCESS);

	/* 4. HEVC native M4 Max panel 3456x2234 (FFmpeg passes 3456x2240 aligned
	 *    ctx/seq while surface is 3456x2234) + USAGE_HINT_ENCODER. */
	VASurfaceAttrib usage_sa = {
		.type = VASurfaceAttribUsageHint,
		.flags = VA_SURFACE_ATTRIB_SETTABLE,
		.value = { .type = VAGenericValueTypeInteger,
			   .value.i = VA_SURFACE_ATTRIB_USAGE_HINT_ENCODER },
	};
	VASurfaceID s_panel;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 3456, 2234,
				      &s_panel, 1, &usage_sa, 1) == VA_STATUS_SUCCESS);
	fill_surface_putimage(s_panel, VA_FOURCC_NV12, 3456, 2234, 0x51, 0x62);

	VAContextID ctx_hevc;
	assert(g_vt.vaCreateContext(&g_va, cfg_hevc, 3456, 2240, 0,
				    &s_panel, 1, &ctx_hevc) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx_hevc, VAEncCodedBufferType, 65536, 1,
				   NULL, &coded_id) == VA_STATUS_SUCCESS);
	VAEncSequenceParameterBufferHEVC hseq = {
		.pic_width_in_luma_samples = 3456,
		.pic_height_in_luma_samples = 2240,
	};
	VAEncPictureParameterBufferHEVC hpic = {
		.coded_buf = coded_id,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	assert(g_vt.vaCreateBuffer(&g_va, ctx_hevc, VAEncSequenceParameterBufferType,
				   sizeof(hseq), 1, &hseq, &seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx_hevc, VAEncPictureParameterBufferType,
				   sizeof(hpic), 1, &hpic, &pic_id) == VA_STATUS_SUCCESS);
	bufs[0] = seq_id;
	bufs[1] = pic_id;
	assert(g_vt.vaBeginPicture(&g_va, ctx_hevc, s_panel) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx_hevc, bufs, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx_hevc) == VA_STATUS_SUCCESS);
	assert(last_output_width == 3456 && last_output_height == 2234);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);

	/* 5. Genuinely undersized 640x360 surface on a 1920x1080 context must fail. */
	VASurfaceID s_small;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &s_small, 1, NULL, 0) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, 1920, 1080, 0, NULL, 0, &ctx) == VA_STATUS_SUCCESS);
	VABufferID c2, p2;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 4096, 1, NULL, &c2) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferH264 pic2 = { .coded_buf = c2 };
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic2), 1, &pic2, &p2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, s_small) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &p2, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_ERROR_INVALID_SURFACE);

	assert(g_vt.vaDestroyBuffer(&g_va, p2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, c2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s_small, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx_hevc) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s_panel, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg_h264) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg_hevc) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static void test_limits(void)
{
	init_ave_driver();

	VAConfigID cfg_h264, cfg_hevc;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   NULL, 0, &cfg_h264) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateConfig(&g_va, VAProfileHEVCMain, VAEntrypointEncSlice,
				   NULL, 0, &cfg_hevc) == VA_STATUS_SUCCESS);

	VAContextID ctx = VA_INVALID_ID;
	/* 1. Odd dimensions rejected. */
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, 641, 360, 0, NULL, 0, &ctx) ==
	       VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED);
	assert(g_vt.vaCreateContext(&g_va, cfg_hevc, 640, 361, 0, NULL, 0, &ctx) ==
	       VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED);

	/* 2. HEVC 4096x2304 rejected (> AVE_HEVC_MAX_SAMPLES), H.264 4096x2304
	 *    and HEVC 4096x2176 / 3456x2234 accepted. */
	assert(g_vt.vaCreateContext(&g_va, cfg_hevc, 4096, 2304, 0, NULL, 0, &ctx) ==
	       VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED);
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, 4096, 2304, 0, NULL, 0, &ctx) ==
	       VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateContext(&g_va, cfg_hevc, 4096, 2176, 0, NULL, 0, &ctx) ==
	       VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	/* 3. HEVC bitrate > 40 Mbps clamped to 40 Mbps (mock STREAMON rejects >40M). */
	VASurfaceID surf;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &surf, 1, NULL, 0) == VA_STATUS_SUCCESS);
	fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360, 0x12, 0x34);

	assert(g_vt.vaCreateContext(&g_va, cfg_hevc, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	VABufferID coded_id, pic_id, rc_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferHEVC hpic = { .coded_buf = coded_id, .pic_fields.bits.idr_pic_flag = 1 };
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(hpic), 1, &hpic, &pic_id) == VA_STATUS_SUCCESS);
	VAEncMiscParameterRateControl rc = { .bits_per_second = 80000000, .target_percentage = 100 };
	rc_id = create_misc_buf(ctx, VAEncMiscParameterTypeRateControl, &rc, sizeof(rc));
	VABufferID bufs[2] = { rc_id, pic_id };
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(last_ctrl_snapshot.bitrate == 40000000);
	assert(last_ctrl_snapshot.bitrate_peak == 80000000);
	assert(g_vt.vaDestroyBuffer(&g_va, rc_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	/* 4. Negotiated VIDIOC_S_FMT(OUTPUT) height mismatch rejected cleanly. */
	inject_sfmt_clamp_height = true;
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferH264 pic = { .coded_buf = coded_id, .pic_fields.bits.idr_pic_flag = 1 };
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &pic_id, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_ERROR_OPERATION_FAILED);
	inject_sfmt_clamp_height = false;
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	/* 5. B_FRAMES=0 rejection with G_CTRL returning >0 fails session start cleanly. */
	inject_bframes_reject = true;
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);
	pic.coded_buf = coded_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &pic_id, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_ERROR_OPERATION_FAILED);
	inject_bframes_reject = false;
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	assert(g_vt.vaDestroySurfaces(&g_va, &surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg_h264) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg_hevc) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();

	/* 6. Failover skips encoder whose dims cannot handle 1920x1080. */
	memset(&g_va, 0, sizeof(g_va));
	memset(&g_vt, 0, sizeof(g_vt));
	g_va.vtable = &g_vt;
	setenv("LIBVA_V4L2_REQUEST_MEDIA_PATH", "/nonexistent-media", 1);
	setenv("LIBVA_V4L2_ENCODER_PATH", "mock-ave0:mock-ave-small:mock-ave1", 1);
	assert(V4L2R_TEST_INIT1(VA_MAJOR_VERSION, VA_MINOR_VERSION)(&g_va) == VA_STATUS_SUCCESS);
	engine_sessions[0] = 2; /* ave0 saturated -> must skip ave-small (max 720p) and land on ave1 */
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   NULL, 0, &cfg_h264) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 1920, 1080,
				      &surf, 1, NULL, 0) == VA_STATUS_SUCCESS);
	fill_surface_putimage(surf, VA_FOURCC_NV12, 1920, 1080, 0x25, 0x36);
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, 1920, 1080, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, surf, 0x25, 0x36);
	assert(last_engine_used == 1);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg_h264) == VA_STATUS_SUCCESS);
	engine_sessions[0] = 0;
	term_ave_driver();
	assert_no_leaks();
}

static void test_modifiers_prime(void)
{
	init_ave_driver();

	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264Main, VAEntrypointEncSlice,
				   NULL, 0, &cfg) == VA_STATUS_SUCCESS);

	uint32_t w = 640, h = 360, stride = 640;
	size_t sz = (size_t)stride * ALIGN_UP(h, 16u) * 3u / 2u;

	/* 1. Non-linear modifier rejected on obj0 and on obj1 of DRM_PRIME_2. */
	int fd0 = create_mock_dmabuf(sz, NULL);
	int fd1 = create_mock_dmabuf((size_t)stride * (h / 2), NULL);
	VADRMPRIMESurfaceDescriptor tiled = {
		.fourcc = VA_FOURCC_NV12,
		.width = w,
		.height = h,
		.num_objects = 1,
		.objects = { { .fd = fd0, .size = (uint32_t)sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_ALLWINNER_TILED } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12,
			.num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, stride * h },
			.pitch = { stride, stride },
		} },
	};
	VASurfaceAttrib sa[2] = {
		{ .type = VASurfaceAttribMemoryType,
		  .flags = VA_SURFACE_ATTRIB_SETTABLE,
		  .value = { .type = VAGenericValueTypeInteger,
			     .value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 } },
		{ .type = VASurfaceAttribExternalBufferDescriptor,
		  .flags = VA_SURFACE_ATTRIB_SETTABLE,
		  .value = { .type = VAGenericValueTypePointer,
			     .value.p = &tiled } },
	};
	VASurfaceID bad_s = VA_INVALID_ID;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h,
				      &bad_s, 1, sa, 2) == VA_STATUS_ERROR_INVALID_PARAMETER);

	/* obj0 linear, obj1 non-linear -> must also be rejected! */
	tiled.num_objects = 2;
	tiled.objects[0].drm_format_modifier = DRM_FORMAT_MOD_LINEAR;
	tiled.objects[1].fd = fd1;
	tiled.objects[1].size = stride * (h / 2);
	tiled.objects[1].drm_format_modifier = DRM_FORMAT_MOD_ALLWINNER_TILED;
	tiled.layers[0].object_index[1] = 1;
	tiled.layers[0].offset[1] = 0;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h,
				      &bad_s, 1, sa, 2) == VA_STATUS_ERROR_INVALID_PARAMETER);
	assert(close(fd0) == 0 && close(fd1) == 0);

	/* 2. 2-fd DRM_PRIME (VASurfaceAttribExternalBuffers) queries real
	 *    per-fd sizes via lseek() instead of using combined ext.data_size. */
	size_t y_sz = (size_t)stride * h;
	size_t uv_sz = (size_t)stride * (h / 2);
	int p_y = create_mock_dmabuf(y_sz, NULL);
	int p_uv = create_mock_dmabuf(uv_sz, NULL);
	memset(mock_dmabuf_ptr(p_y, NULL), 0x2a, y_sz);
	memset(mock_dmabuf_ptr(p_uv, NULL), 0x9b, uv_sz);
	uintptr_t ext_bufs[2] = { (uintptr_t)p_y, (uintptr_t)p_uv };
	VASurfaceAttribExternalBuffers ext = {
		.pixel_format = VA_FOURCC_NV12,
		.width = w,
		.height = h,
		.data_size = (uint32_t)(y_sz + uv_sz), /* combined > each fd! */
		.num_planes = 2,
		.pitches = { stride, stride },
		.offsets = { 0, 0 },
		.buffers = ext_bufs,
		.num_buffers = 2,
	};
	sa[0].value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME;
	sa[1].value.value.p = &ext;
	VASurfaceID s_2fd;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h,
				      &s_2fd, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(p_y) == 0 && close(p_uv) == 0);

	VAContextID ctx;
	assert(g_vt.vaCreateContext(&g_va, cfg, (int)w, (int)h, 0,
				    &s_2fd, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s_2fd, 0x2a, 0x9b);
	assert(last_output_memory == V4L2_MEMORY_MMAP);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	/* 3. Mid-stream DMABUF layout change: frame 0 latches V4L2_MEMORY_DMABUF
	 *    (tight aligned surface), frame 1 submits the 2-fd surface -> bounces
	 *    cleanly through encoder-allocated bounce DMA-BUF; frame 2 returns
	 *    to zero-copy DMABUF! */
	VASurfaceID s_tight;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h,
				      &s_tight, 1, NULL, 0) == VA_STATUS_SUCCESS);
	fill_surface_putimage(s_tight, VA_FOURCC_NV12, (int)w, (int)h, 0x41, 0x52);

	assert(g_vt.vaCreateContext(&g_va, cfg, (int)w, (int)h, 0,
				    &s_tight, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s_tight, 0x41, 0x52);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	/* Frame 1: incompatible 2-fd surface on active DMABUF queue -> bounce! */
	run_one_h264_frame(ctx, s_2fd, 0x2a, 0x9b);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	/* Frame 2: back to zero-copy DMABUF on the same session! */
	fill_surface_putimage(s_tight, VA_FOURCC_NV12, (int)w, (int)h, 0x63, 0x74);
	run_one_h264_frame(ctx, s_tight, 0x63, 0x74);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);

	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s_tight, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s_2fd, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static void check_startup_bitrate(VASurfaceID surf, uint32_t mode, int error,
				  bool persist)
{
	VAConfigAttrib attr = { .type = VAConfigAttribRateControl, .value = mode };
	VAConfigID cfg;
	VAContextID ctx;
	VABufferID coded, bufs[2];
	VAEncSequenceParameterBufferH264 seq = { .bits_per_second = 6000000 };

	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   &attr, 1, &cfg) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1,
				   NULL, &coded) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferH264 pic = {
		.coded_buf = coded,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSequenceParameterBufferType,
				   sizeof(seq), 1, &seq, &bufs[0]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
				   sizeof(pic), 1, &pic, &bufs[1]) == VA_STATUS_SUCCESS);

	inject_bitrate_errno = error;
	inject_bitrate_persist = persist;
	for (int frame = 0; frame < 3; frame++) {
		assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
		assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, 2) == VA_STATUS_SUCCESS);
		VAStatus status = g_vt.vaEndPicture(&g_va, ctx);
		if (error == EIO) {
			assert(status == VA_STATUS_ERROR_OPERATION_FAILED);
			assert(!inject_bitrate_errno);
			break;
		}
		assert(status == VA_STATUS_SUCCESS);
		check_coded(coded, 0x11, 0x22);
		if (error == 0) {
			assert(last_ctrl_snapshot.bitrate == 6000000);
			assert(last_ctrl_snapshot.bitrate_writes == 1u);
		} else if (error == ENOTTY || error == EOPNOTSUPP) {
			assert(last_ctrl_snapshot.bitrate == 4000000);
			assert(last_ctrl_snapshot.bitrate_writes == 1u);
		} else if (persist) {
			/* Persistent EINVAL is bounded to startup plus one live retry. */
			assert(last_ctrl_snapshot.bitrate == 4000000);
			assert(last_ctrl_snapshot.bitrate_writes == (frame == 0 ? 1u : 2u));
		} else {
			/* Startup-only EINVAL leaves rate uncached and applies on frame 1. */
			assert(last_ctrl_snapshot.bitrate == (frame == 0 ? 4000000 : 6000000));
			assert(last_ctrl_snapshot.bitrate_writes == (frame == 0 ? 1u : 2u));
		}
	}
	inject_bitrate_errno = 0;
	inject_bitrate_persist = false;

	assert(g_vt.vaDestroyBuffer(&g_va, bufs[0]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, bufs[1]) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
}

static void check_live_bitrate_einval_recovery(VASurfaceID surf)
{
	VAConfigAttrib attr = { .type = VAConfigAttribRateControl, .value = VA_RC_CBR };
	VAConfigID cfg;
	VAContextID ctx;
	VABufferID coded, seq_id, pic_id, rc_id;
	VAEncSequenceParameterBufferH264 seq = { .bits_per_second = 6000000 };
	VAEncMiscParameterBuffer *misc;
	VAEncMiscParameterRateControl *rc;
	unsigned char rc_buf[sizeof(*misc) + sizeof(*rc)];

	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   &attr, 1, &cfg) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1,
				   NULL, &coded) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferH264 pic = {
		.coded_buf = coded,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSequenceParameterBufferType,
				   sizeof(seq), 1, &seq, &seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
				   sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);

	/* Frame 0: startup succeeds at 6 Mbps. */
	VABufferID start_bufs[2] = { seq_id, pic_id };
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, start_bufs, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(last_ctrl_snapshot.bitrate == 6000000);
	assert(last_ctrl_snapshot.bitrate_writes == 1u);

	/* Frame 1: live 9 Mbps rejected with EINVAL; Frame 2: same 9 Mbps not spammed. */
	memset(rc_buf, 0, sizeof(rc_buf));
	misc = (VAEncMiscParameterBuffer *)rc_buf;
	misc->type = VAEncMiscParameterTypeRateControl;
	rc = (VAEncMiscParameterRateControl *)misc->data;
	rc->bits_per_second = 9000000;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncMiscParameterBufferType,
				   sizeof(rc_buf), 1, rc_buf, &rc_id) == VA_STATUS_SUCCESS);
	VABufferID rc_bufs[2] = { rc_id, pic_id };
	inject_bitrate_errno = EINVAL;
	inject_bitrate_persist = true;
	for (int f = 0; f < 2; f++) {
		assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
		assert(g_vt.vaRenderPicture(&g_va, ctx, rc_bufs, 2) == VA_STATUS_SUCCESS);
		assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
		assert(last_ctrl_snapshot.bitrate == 6000000);
		assert(last_ctrl_snapshot.bitrate_writes == 2u);
	}
	assert(g_vt.vaDestroyBuffer(&g_va, rc_id) == VA_STATUS_SUCCESS);

	/* Frame 3: subsequent valid 7 Mbps change still succeeds. */
	inject_bitrate_errno = 0;
	inject_bitrate_persist = false;
	rc->bits_per_second = 7000000;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncMiscParameterBufferType,
				   sizeof(rc_buf), 1, rc_buf, &rc_id) == VA_STATUS_SUCCESS);
	rc_bufs[0] = rc_id;
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, rc_bufs, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(last_ctrl_snapshot.bitrate == 7000000);
	assert(last_ctrl_snapshot.bitrate_writes == 3u);

	assert(g_vt.vaDestroyBuffer(&g_va, rc_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
}

static void test_rc_qp(void)
{
	init_ave_driver();

	/* 1. VBR bitrate must NOT double when SequenceParam follows MiscRC
	 *    or repeats on a later IDR. */
	VAConfigAttrib vbr_attrs[] = {
		{ .type = VAConfigAttribRTFormat, .value = VA_RT_FORMAT_YUV420 },
		{ .type = VAConfigAttribRateControl, .value = VA_RC_VBR },
	};
	VAConfigID cfg_vbr;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   vbr_attrs, 2, &cfg_vbr) == VA_STATUS_SUCCESS);
	VASurfaceID surf;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &surf, 1, NULL, 0) == VA_STATUS_SUCCESS);
	fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360, 0x11, 0x22);

	check_startup_bitrate(surf, VA_RC_CBR, ENOTTY, true);
	check_startup_bitrate(surf, VA_RC_VBR, EOPNOTSUPP, true);
	check_startup_bitrate(surf, VA_RC_VBR, EINVAL, true);
	check_startup_bitrate(surf, VA_RC_CBR, EINVAL, false);
	check_startup_bitrate(surf, VA_RC_VBR, EINVAL, false);
	check_startup_bitrate(surf, VA_RC_CBR, 0, false);
	check_startup_bitrate(surf, VA_RC_VBR, 0, false);
	check_startup_bitrate(surf, VA_RC_CBR, EIO, false);
	check_startup_bitrate(surf, VA_RC_VBR, EIO, false);
	check_live_bitrate_einval_recovery(surf);

	VAContextID ctx;
	assert(g_vt.vaCreateContext(&g_va, cfg_vbr, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	VABufferID coded_id, seq_id, pic_id, rc_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);

	VAEncMiscParameterRateControl rc = {
		.bits_per_second = 10000000, /* peak 10M @ 50% -> target 5M */
		.target_percentage = 50,
	};
	VAEncSequenceParameterBufferH264 seq = {
		.bits_per_second = 10000000, /* FFmpeg puts peak here! */
	};
	VAEncPictureParameterBufferH264 pic = {
		.coded_buf = coded_id,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	rc_id = create_misc_buf(ctx, VAEncMiscParameterTypeRateControl, &rc, sizeof(rc));
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSequenceParameterBufferType, sizeof(seq), 1, &seq, &seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);
	/* Submit MiscRC BEFORE SeqParam! */
	VABufferID bufs[3] = { rc_id, seq_id, pic_id };
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, 3) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(last_ctrl_snapshot.bitrate == 5000000);
	assert(last_ctrl_snapshot.bitrate_peak == 10000000);

	/* Frame 1: repeat SequenceParam on another IDR without MiscRC -> still 5M! */
	VABufferID bufs2[2] = { seq_id, pic_id };
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, bufs2, 2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(last_ctrl_snapshot.bitrate == 5000000);

	assert(g_vt.vaDestroyBuffer(&g_va, rc_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, seq_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	/* 2. CQP: slice-before-pic, multi-slice non-accumulation, and no frame-0
	 *    IDR negative slice_qp_delta bias (FFmpeg i_quant_factor = 0.8). */
	VAConfigAttrib cqp_attrs[] = {
		{ .type = VAConfigAttribRTFormat, .value = VA_RT_FORMAT_YUV420 },
		{ .type = VAConfigAttribRateControl, .value = VA_RC_CQP },
	};
	VAConfigID cfg_cqp;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileHEVCMain, VAEntrypointEncSlice,
				   cqp_attrs, 2, &cfg_cqp) == VA_STATUS_SUCCESS);

	/* 2a. IDR frame with pic_init_qp=26 and negative slice_qp_delta=-5 ->
	 *     must latch QP 26 (ave_cq_qp[64] == 26), NOT biased down to 21! */
	assert(g_vt.vaCreateContext(&g_va, cfg_cqp, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferHEVC hpic = {
		.coded_buf = coded_id,
		.pic_init_qp = 26,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	VAEncSliceParameterBufferHEVC hsl = {
		.slice_type = 2,
		.slice_qp_delta = -5,
	};
	VABufferID sl1, sl2;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(hpic), 1, &hpic, &pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSliceParameterBufferType, sizeof(hsl), 1, &hsl, &sl1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSliceParameterBufferType, sizeof(hsl), 1, &hsl, &sl2) == VA_STATUS_SUCCESS);
	/* Submit slices BEFORE pic and twice (multi-slice)! */
	VABufferID cqp_bufs[3] = { sl1, sl2, pic_id };
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, cqp_bufs, 3) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(last_ctrl_snapshot.constant_quality == 64); /* QP 26 -> quality 64 */
	assert(g_vt.vaDestroyBuffer(&g_va, sl1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, sl2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	/* 2b. Multi-slice positive delta (+4 on two slices, slice-before-pic) ->
	 *     must apply +4 ONCE (26+4=30 -> quality 56), NOT +8 (34)! */
	assert(g_vt.vaCreateContext(&g_va, cfg_cqp, 640, 360, 0, &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);
	hpic.coded_buf = coded_id;
	hpic.pic_init_qp = 26;
	hpic.pic_fields.bits.idr_pic_flag = 0;
	hsl.slice_type = 1;
	hsl.slice_qp_delta = 4;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType, sizeof(hpic), 1, &hpic, &pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSliceParameterBufferType, sizeof(hsl), 1, &hsl, &sl1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSliceParameterBufferType, sizeof(hsl), 1, &hsl, &sl2) == VA_STATUS_SUCCESS);
	cqp_bufs[0] = sl1;
	cqp_bufs[1] = sl2;
	cqp_bufs[2] = pic_id;
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, cqp_bufs, 3) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(last_ctrl_snapshot.constant_quality == 55); /* QP 30 -> first match ave_cq_qp[55] == 30 (NOT +8 -> QP 34 / 46) */

	assert(g_vt.vaDestroyBuffer(&g_va, sl1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, sl2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg_vbr) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg_cqp) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

struct enc_thread_args {
	VAContextID ctx;
	VASurfaceID surf;
	VABufferID coded_id;
	VAStatus status;
	VAStatus sync_status;
};

static void *enc_end_thread(void *arg)
{
	struct enc_thread_args *a = arg;
	VABufferID pic_id;
	VAEncPictureParameterBufferH264 pic = {
		.coded_buf = a->coded_id,
		.pic_fields.bits.idr_pic_flag = 1,
	};

	assert(g_vt.vaCreateBuffer(&g_va, a->ctx, VAEncPictureParameterBufferType,
				   sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, a->ctx, a->surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, a->ctx, &pic_id, 1) == VA_STATUS_SUCCESS);
	a->status = g_vt.vaEndPicture(&g_va, a->ctx);
	/* EndPicture only queues the frame: the blocking V4L2 dequeue runs
	 * when the frame is collected. */
	a->sync_status = g_vt.vaSyncSurface(&g_va, a->surf);
	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	return NULL;
}

static void *destroy_ctx_thread(void *arg)
{
	VAContextID *cid = arg;
	assert(g_vt.vaDestroyContext(&g_va, *cid) == VA_STATUS_SUCCESS);
	return NULL;
}

static void test_concurrency_uaf(void)
{
	init_ave_driver();
	v4l2r_overlap_configure(true);

	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264Main, VAEntrypointEncSlice,
				   NULL, 0, &cfg) == VA_STATUS_SUCCESS);
	VASurfaceID s1, s2;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &s1, 1, NULL, 0) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &s2, 1, NULL, 0) == VA_STATUS_SUCCESS);
	fill_surface_putimage(s1, VA_FOURCC_NV12, 640, 360, 0x31, 0x42);
	fill_surface_putimage(s2, VA_FOURCC_NV12, 640, 360, 0x53, 0x64);

	VAContextID ctx1, ctx2;
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, &s1, 1, &ctx1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, 0, &s2, 1, &ctx2) == VA_STATUS_SUCCESS);

	/* 1. Concurrent vaDestroyBuffer(coded_buf) while the frame's collection
	 *    is blocked in V4L2 poll() -> MUST return INVALID_BUFFER with zero
	 *    UAF, and ctx1 remains usable for subsequent frames! */
	VABufferID doomed_coded;
	assert(g_vt.vaCreateBuffer(&g_va, ctx1, VAEncCodedBufferType, 16, 1,
				   NULL, &doomed_coded) == VA_STATUS_SUCCESS);

	pthread_mutex_lock(&mock_lock);
	poll_hold_engine[0] = true;
	pthread_mutex_unlock(&mock_lock);

	struct enc_thread_args a1 = { .ctx = ctx1, .surf = s1, .coded_id = doomed_coded };
	pthread_t t1;
	assert(pthread_create(&t1, NULL, enc_end_thread, &a1) == 0);

	/* Wait until t1 is paused inside poll() (outside api_mutex!). */
	pthread_mutex_lock(&mock_lock);
	while (poll_waiting_count < 1)
		pthread_cond_wait(&mock_cond, &mock_lock);
	pthread_mutex_unlock(&mock_lock);

	/* While ctx1 is blocked in poll():
	 *  - Destroy its coded_buf (tests Blocker #3 UAF fix!).
	 *  - Re-entering BeginPicture/EndPicture on ctx1 must fail cleanly. */
	assert(g_vt.vaDestroyBuffer(&g_va, doomed_coded) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx1) == VA_STATUS_ERROR_OPERATION_FAILED);
	assert(g_vt.vaBeginPicture(&g_va, ctx1, s1) == VA_STATUS_ERROR_OPERATION_FAILED);

	/* Release t1's poll(). */
	pthread_mutex_lock(&mock_lock);
	poll_hold_engine[0] = false;
	pthread_cond_broadcast(&mock_cond);
	pthread_mutex_unlock(&mock_lock);

	assert(pthread_join(t1, NULL) == 0);
	assert(a1.status == VA_STATUS_SUCCESS);
	assert(a1.sync_status == VA_STATUS_ERROR_INVALID_BUFFER);

	/* ctx1 must still encode the next frame cleanly. */
	run_one_h264_frame(ctx1, s1, 0x31, 0x42);

	/* 2. Concurrent BufferSetNumElements + MapBuffer + BufferInfo while
	 *    frames are queued and collected, plus two encode contexts
	 *    overlapping inside poll() simultaneously (proves api_mutex is
	 *    unlocked during I/O!). */
	VABufferID c1, c2;
	assert(g_vt.vaCreateBuffer(&g_va, ctx1, VAEncCodedBufferType, 16, 1, NULL, &c1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx2, VAEncCodedBufferType, 16, 1, NULL, &c2) == VA_STATUS_SUCCESS);

	pthread_mutex_lock(&mock_lock);
	poll_barrier_target = 2;
	poll_barrier_arrived = 0;
	poll_max_concurrent = 0;
	pthread_mutex_unlock(&mock_lock);

	struct enc_thread_args p1 = { .ctx = ctx1, .surf = s1, .coded_id = c1 };
	struct enc_thread_args p2 = { .ctx = ctx2, .surf = s2, .coded_id = c2 };
	pthread_t tp1, tp2;
	assert(pthread_create(&tp1, NULL, enc_end_thread, &p1) == 0);
	assert(pthread_create(&tp2, NULL, enc_end_thread, &p2) == 0);

	/* Hammer BufferSetNumElements/MapBuffer/BufferInfo concurrently! */
	for (int iter = 0; iter < 50; iter++) {
		void *mapped = NULL;
		VABufferType bt;
		unsigned int bsz, bcnt;
		assert(g_vt.vaBufferSetNumElements(&g_va, c1, (unsigned int)(16 + (iter % 8))) == VA_STATUS_SUCCESS);
		assert(g_vt.vaMapBuffer(&g_va, c1, &mapped) == VA_STATUS_SUCCESS);
		assert(mapped != NULL);
		assert(g_vt.vaUnmapBuffer(&g_va, c1) == VA_STATUS_SUCCESS);
		assert(g_vt.vaBufferInfo(&g_va, c1, &bt, &bsz, &bcnt) == VA_STATUS_SUCCESS);
	}

	assert(pthread_join(tp1, NULL) == 0);
	assert(pthread_join(tp2, NULL) == 0);
	assert(p1.status == VA_STATUS_SUCCESS && p2.status == VA_STATUS_SUCCESS);
	assert(p1.sync_status == VA_STATUS_SUCCESS &&
	       p2.sync_status == VA_STATUS_SUCCESS);

	pthread_mutex_lock(&mock_lock);
	assert(poll_max_concurrent == 2);
	poll_barrier_target = 0;
	pthread_mutex_unlock(&mock_lock);

	/* 3. Concurrent vaDestroyContext(ctx1) waits for in-flight encode I/O
	 *    while releasing api_mutex so ctx2 can complete freely! */
	pthread_mutex_lock(&mock_lock);
	poll_hold_engine[0] = true;
	pthread_mutex_unlock(&mock_lock);

	/* Move ctx2 to ave1 by filling ave0 limit = 1 for ctx1? Even simpler:
	 * pause engine 0 for ctx1, and verify vaDestroyContext(ctx1) blocks on
	 * io_cond while vaSyncSurface/vaQuerySurfaceStatus on s2 proceeds! */
	struct enc_thread_args d1 = { .ctx = ctx1, .surf = s1, .coded_id = c1 };
	pthread_t te, td;
	assert(pthread_create(&te, NULL, enc_end_thread, &d1) == 0);

	pthread_mutex_lock(&mock_lock);
	while (poll_waiting_count < 1)
		pthread_cond_wait(&mock_cond, &mock_lock);
	pthread_mutex_unlock(&mock_lock);

	assert(pthread_create(&td, NULL, destroy_ctx_thread, &ctx1) == 0);
	/* Give destroy_ctx_thread a brief moment to enter io_cond wait, then
	 * call a LOCKED entrypoint (vaSyncSurface) to verify api_mutex is NOT
	 * held by either thread! */
	usleep(10000);
	assert(g_vt.vaSyncSurface(&g_va, s2) == VA_STATUS_SUCCESS);

	/* Release ctx1's poll() -> its collection finishes, wakes DestroyContext! */
	pthread_mutex_lock(&mock_lock);
	poll_hold_engine[0] = false;
	pthread_cond_broadcast(&mock_cond);
	pthread_mutex_unlock(&mock_lock);

	assert(pthread_join(te, NULL) == 0);
	assert(pthread_join(td, NULL) == 0);
	assert(d1.status == VA_STATUS_SUCCESS && d1.sync_status == VA_STATUS_SUCCESS);

	/* Verify api_mutex serialization invariant never violated! */
	struct v4l2r_overlap_stats stats = v4l2r_overlap_snapshot();
	assert(stats.max_locked_active <= 1);
	v4l2r_overlap_configure(false);

	assert(g_vt.vaDestroyBuffer(&g_va, c1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, c2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx2) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s1, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s2, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

struct sync_thread_args {
	VASurfaceID surf;
	VAStatus status;
};

static void *sync_surface_thread(void *arg)
{
	struct sync_thread_args *a = arg;

	a->status = g_vt.vaSyncSurface(&g_va, a->surf);
	return NULL;
}

static void *destroy_surface_thread(void *arg)
{
	struct sync_thread_args *a = arg;

	a->status = g_vt.vaDestroySurfaces(&g_va, &a->surf, 1);
	return NULL;
}

/* While one thread collects a frame (blocked in poll() with api_mutex
 * dropped), another waits on the same source and a third destroys it.
 * Nothing may touch the freed surface (run under ASan). */
static void test_async_teardown_race(void)
{
	init_ave_driver();

	VAConfigID cfg;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264Main, VAEntrypointEncSlice,
				   NULL, 0, &cfg) == VA_STATUS_SUCCESS);
	VASurfaceID surf;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, 640, 360,
				      &surf, 1, NULL, 0) == VA_STATUS_SUCCESS);
	fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360, 0xd1, 0xe2);
	VAContextID ctx = spread_create(cfg, &surf);
	VABufferID coded, pic;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL, &coded) == VA_STATUS_SUCCESS);

	pthread_mutex_lock(&mock_lock);
	poll_hold_engine[0] = true;
	pthread_mutex_unlock(&mock_lock);
	queue_h264_frame(ctx, surf, coded, &pic);

	struct sync_thread_args collector = { .surf = surf };
	struct sync_thread_args waiter = { .surf = surf };
	struct sync_thread_args destroyer = { .surf = surf };
	pthread_t tc, tw, td;

	assert(pthread_create(&tc, NULL, sync_surface_thread, &collector) == 0);
	pthread_mutex_lock(&mock_lock);
	while (poll_waiting_count < 1)
		pthread_cond_wait(&mock_cond, &mock_lock);
	pthread_mutex_unlock(&mock_lock);
	assert(pthread_create(&tw, NULL, sync_surface_thread, &waiter) == 0);
	assert(pthread_create(&td, NULL, destroy_surface_thread, &destroyer) == 0);
	usleep(10000);

	pthread_mutex_lock(&mock_lock);
	poll_hold_engine[0] = false;
	pthread_cond_broadcast(&mock_cond);
	pthread_mutex_unlock(&mock_lock);
	assert(pthread_join(tc, NULL) == 0);
	assert(pthread_join(tw, NULL) == 0);
	assert(pthread_join(td, NULL) == 0);

	assert(destroyer.status == VA_STATUS_SUCCESS);
	assert(collector.status == VA_STATUS_SUCCESS ||
	       collector.status == VA_STATUS_ERROR_INVALID_SURFACE);
	assert(waiter.status == VA_STATUS_SUCCESS ||
	       waiter.status == VA_STATUS_ERROR_INVALID_SURFACE);
	assert(frames_in_flight == 0);
	check_coded(coded, 0xd1, 0xe2);

	assert(g_vt.vaDestroyBuffer(&g_va, pic) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

static void test_force_keyframe_gop(void)
{
	init_ave_driver();

	/* Part 1: periodic GOP-boundary IDRs skip FORCE_KEY_FRAME while unshifted;
	 * once a mid-GOP forced IDR succeeds, subsequent IDR requests (including
	 * ordinal % gop == 0) are sent rather than skipped on non-phase-resetting
	 * encoders. */
	VAConfigAttrib attribs[2] = {
		{ .type = VAConfigAttribRTFormat, .value = VA_RT_FORMAT_YUV420 },
		{ .type = VAConfigAttribRateControl, .value = VA_RC_VBR },
	};
	VAConfigID cfg = VA_INVALID_ID;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264High, VAEntrypointEncSlice,
				   attribs, 2, &cfg) == VA_STATUS_SUCCESS);

	VASurfaceID surf = VA_INVALID_SURFACE;
	assert(g_vt.vaCreateSurfaces(&g_va, 640, 360, VA_RT_FORMAT_YUV420, 1,
				     &surf) == VA_STATUS_SUCCESS);
	VAContextID ctx = VA_INVALID_ID;
	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, VA_PROGRESSIVE,
				    &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	VABufferID coded_id = VA_INVALID_ID;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType,
				   64 * 1024, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);

	VAEncSequenceParameterBufferH264 seq = { 0 };
	seq.picture_width_in_mbs = 40;
	seq.picture_height_in_mbs = 23;
	seq.intra_period = 3;
	seq.intra_idr_period = 3;
	seq.level_idc = 41;

	VAEncPictureParameterBufferH264 pic = { 0 };
	pic.coded_buf = coded_id;
	pic.pic_init_qp = 26;

	VAEncSliceParameterBufferH264 sl = { 0 };

	/* Frame 0: initial IDR (count=0).
	 * Frame 3: natural periodic IDR at ordinal 3 % 3 == 0 (skipped, count=0).
	 * Frame 4: mid-GOP IDR (sent, sets gop_phase_shifted, count=1).
	 * Frame 6: subsequent IDR at ordinal 6 % 3 == 0 (sent, count=2).
	 * Frame 7: subsequent IDR at 4 + 3 (sent, count=3).
	 * Frame 9: subsequent IDR at ordinal 9 % 3 == 0 (sent, count=4). */
	for (unsigned int frame = 0; frame <= 9; frame++) {
		bool want_idr = (frame == 0 || frame == 3 || frame == 4 ||
				 frame == 6 || frame == 7 || frame == 9);
		VABufferID bufs[3];
		int nb = 0;

		fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360,
				      (uint8_t)(0x20 + frame), 0x80);
		if (frame == 0)
			assert(g_vt.vaCreateBuffer(&g_va, ctx,
						   VAEncSequenceParameterBufferType,
						   sizeof(seq), 1, &seq,
						   &bufs[nb++]) == VA_STATUS_SUCCESS);
		pic.pic_fields.bits.idr_pic_flag = want_idr ? 1 : 0;
		sl.slice_type = want_idr ? 2 : 0;
		assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
					   sizeof(pic), 1, &pic, &bufs[nb++]) == VA_STATUS_SUCCESS);
		assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSliceParameterBufferType,
					   sizeof(sl), 1, &sl, &bufs[nb++]) == VA_STATUS_SUCCESS);
		assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
		assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, nb) == VA_STATUS_SUCCESS);
		assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
		assert(g_vt.vaSyncSurface(&g_va, surf) == VA_STATUS_SUCCESS);
		for (int i = 0; i < nb; i++)
			assert(g_vt.vaDestroyBuffer(&g_va, bufs[i]) == VA_STATUS_SUCCESS);

		if (frame <= 3)
			assert(last_ctrl_snapshot.force_keyframe_count == 0);
		else if (frame < 6)
			assert(last_ctrl_snapshot.force_keyframe_count == 1);
		else if (frame == 6)
			assert(last_ctrl_snapshot.force_keyframe_count == 2);
		else if (frame < 9)
			assert(last_ctrl_snapshot.force_keyframe_count == 3);
		else
			assert(last_ctrl_snapshot.force_keyframe_count == 4);
	}

	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	/* Part 2: -EOPNOTSUPP on mid-GOP FORCE_KEY_FRAME is handled gracefully
	 * and latched so subsequent mid-GOP requests do not spam the ioctl. */
	inject_force_keyframe_eopnotsupp = true;
	last_ctrl_snapshot.force_keyframe_count = 0;

	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, VA_PROGRESSIVE,
				    &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType,
				   64 * 1024, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);
	seq.intra_period = 30;
	seq.intra_idr_period = 30;
	pic.coded_buf = coded_id;

	for (unsigned int frame = 0; frame < 3; frame++) {
		VABufferID bufs[2];
		int nb = 0;

		fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360,
				      (uint8_t)(0x40 + frame), 0x90);
		if (frame == 0)
			assert(g_vt.vaCreateBuffer(&g_va, ctx,
						   VAEncSequenceParameterBufferType,
						   sizeof(seq), 1, &seq,
						   &bufs[nb++]) == VA_STATUS_SUCCESS);
		pic.pic_fields.bits.idr_pic_flag = 1;
		assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
					   sizeof(pic), 1, &pic, &bufs[nb++]) == VA_STATUS_SUCCESS);
		assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
		assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, nb) == VA_STATUS_SUCCESS);
		assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
		assert(g_vt.vaSyncSurface(&g_va, surf) == VA_STATUS_SUCCESS);
		for (int i = 0; i < nb; i++)
			assert(g_vt.vaDestroyBuffer(&g_va, bufs[i]) == VA_STATUS_SUCCESS);

		if (frame == 0)
			assert(last_ctrl_snapshot.force_keyframe_count == 0);
		else
			assert(last_ctrl_snapshot.force_keyframe_count == 1);
	}

	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);

	/* Part 3: applied_gop_size latches the driver-clamped ctrl.value from
	 * VIDIOC_S_CTRL(GOP_SIZE), and a mid-stream SPS changing intra_period
	 * while streaming must not cause FORCE_KEY_FRAME to be skipped. */
	inject_force_keyframe_eopnotsupp = false;
	inject_gop_size_clamp = 4;
	last_ctrl_snapshot.force_keyframe_count = 0;

	assert(g_vt.vaCreateContext(&g_va, cfg, 640, 360, VA_PROGRESSIVE,
				    &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType,
				   64 * 1024, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);
	seq.intra_period = 8;
	seq.intra_idr_period = 8;
	pic.coded_buf = coded_id;

	/* Frame 0: initial IDR; driver clamps GOP_SIZE 8 -> 4.
	 * Frame 4: IDR at 4 % 4 == 0 (skipped because clamped GOP is 4, not 8).
	 * Frame 6: mid-stream SPS sets intra_period=3, and IDR is requested at
	 *          6 % 3 == 0; must NOT skip because kernel latched GOP 4. */
	for (unsigned int frame = 0; frame <= 6; frame++) {
		bool want_idr = (frame == 0 || frame == 4 || frame == 6);
		VABufferID bufs[3];
		int nb = 0;

		fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360,
				      (uint8_t)(0x60 + frame), 0xa0);
		if (frame == 0) {
			assert(g_vt.vaCreateBuffer(&g_va, ctx,
						   VAEncSequenceParameterBufferType,
						   sizeof(seq), 1, &seq,
						   &bufs[nb++]) == VA_STATUS_SUCCESS);
		} else if (frame == 6) {
			VAEncSequenceParameterBufferH264 new_seq = seq;
			new_seq.intra_period = 3;
			new_seq.intra_idr_period = 3;
			assert(g_vt.vaCreateBuffer(&g_va, ctx,
						   VAEncSequenceParameterBufferType,
						   sizeof(new_seq), 1, &new_seq,
						   &bufs[nb++]) == VA_STATUS_SUCCESS);
		}
		pic.pic_fields.bits.idr_pic_flag = want_idr ? 1 : 0;
		sl.slice_type = want_idr ? 2 : 0;
		assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
					   sizeof(pic), 1, &pic, &bufs[nb++]) == VA_STATUS_SUCCESS);
		assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSliceParameterBufferType,
					   sizeof(sl), 1, &sl, &bufs[nb++]) == VA_STATUS_SUCCESS);
		assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
		assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, nb) == VA_STATUS_SUCCESS);
		assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
		assert(g_vt.vaSyncSurface(&g_va, surf) == VA_STATUS_SUCCESS);
		for (int i = 0; i < nb; i++)
			assert(g_vt.vaDestroyBuffer(&g_va, bufs[i]) == VA_STATUS_SUCCESS);

		if (frame == 0)
			assert(last_ctrl_snapshot.gop_size == 4);
		if (frame < 6)
			assert(last_ctrl_snapshot.force_keyframe_count == 0);
		else
			assert(last_ctrl_snapshot.force_keyframe_count == 1);
	}
	inject_gop_size_clamp = 0;

	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg) == VA_STATUS_SUCCESS);

#ifdef V4L2_PIX_FMT_HEVC
	/* Part 4: in HEVC CQP mode, periodic IDR requests must still send
	 * FORCE_KEY_FRAME without shifting GOP phase; periodic non-IDR intra
	 * requests and HEVC VBR periodic IDRs remain skipped. */
	VAConfigAttrib hevc_cqp_attribs[2] = {
		{ .type = VAConfigAttribRTFormat, .value = VA_RT_FORMAT_YUV420 },
		{ .type = VAConfigAttribRateControl, .value = VA_RC_CQP },
	};
	VAConfigAttrib hevc_vbr_attribs[2] = {
		{ .type = VAConfigAttribRTFormat, .value = VA_RT_FORMAT_YUV420 },
		{ .type = VAConfigAttribRateControl, .value = VA_RC_VBR },
	};
	VAConfigID hevc_cfg = VA_INVALID_ID;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileHEVCMain, VAEntrypointEncSlice,
				   hevc_cqp_attribs, 2, &hevc_cfg) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateSurfaces(&g_va, 640, 360, VA_RT_FORMAT_YUV420, 1,
				     &surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateContext(&g_va, hevc_cfg, 640, 360, VA_PROGRESSIVE,
				    &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType,
				   64 * 1024, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);
	last_ctrl_snapshot.force_keyframe_count = 0;

	VAEncSequenceParameterBufferHEVC hseq = {
		.pic_width_in_luma_samples = 640,
		.pic_height_in_luma_samples = 360,
		.intra_period = 3,
		.intra_idr_period = 3,
		.general_level_idc = 93,
	};
	VAEncPictureParameterBufferHEVC hpic = {
		.coded_buf = coded_id,
		.pic_init_qp = 26,
	};
	VAEncSliceParameterBufferHEVC hsl = { 0 };

	for (unsigned int frame = 0; frame <= 9; frame++) {
		bool want_idr = (frame == 0 || frame == 3 || frame == 9);
		bool want_intra = (frame == 6);
		VABufferID bufs[3];
		int nb = 0;

		fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360,
				      (uint8_t)(0x70 + frame), 0x80);
		if (frame == 0)
			assert(g_vt.vaCreateBuffer(&g_va, ctx,
						   VAEncSequenceParameterBufferType,
						   sizeof(hseq), 1, &hseq,
						   &bufs[nb++]) == VA_STATUS_SUCCESS);
		hpic.pic_fields.bits.idr_pic_flag = want_idr ? 1 : 0;
		hpic.pic_fields.bits.coding_type = (want_idr || want_intra) ? 1 : 2;
		hsl.slice_type = (want_idr || want_intra) ? 2 : 1;
		assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
					   sizeof(hpic), 1, &hpic, &bufs[nb++]) == VA_STATUS_SUCCESS);
		assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSliceParameterBufferType,
					   sizeof(hsl), 1, &hsl, &bufs[nb++]) == VA_STATUS_SUCCESS);
		assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
		assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, nb) == VA_STATUS_SUCCESS);
		assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
		assert(g_vt.vaSyncSurface(&g_va, surf) == VA_STATUS_SUCCESS);
		for (int i = 0; i < nb; i++)
			assert(g_vt.vaDestroyBuffer(&g_va, bufs[i]) == VA_STATUS_SUCCESS);

		if (frame < 3)
			assert(last_ctrl_snapshot.force_keyframe_count == 0);
		else if (frame < 9)
			assert(last_ctrl_snapshot.force_keyframe_count == 1);
		else
			assert(last_ctrl_snapshot.force_keyframe_count == 2);
	}
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, hevc_cfg) == VA_STATUS_SUCCESS);

	assert(g_vt.vaCreateConfig(&g_va, VAProfileHEVCMain, VAEntrypointEncSlice,
				   hevc_vbr_attribs, 2, &hevc_cfg) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateContext(&g_va, hevc_cfg, 640, 360, VA_PROGRESSIVE,
				    &surf, 1, &ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType,
				   64 * 1024, 1, NULL, &coded_id) == VA_STATUS_SUCCESS);
	hpic.coded_buf = coded_id;
	last_ctrl_snapshot.force_keyframe_count = 0;

	for (unsigned int frame = 0; frame <= 3; frame++) {
		bool want_idr = (frame == 0 || frame == 3);
		VABufferID bufs[3];
		int nb = 0;

		fill_surface_putimage(surf, VA_FOURCC_NV12, 640, 360,
				      (uint8_t)(0x80 + frame), 0x80);
		if (frame == 0)
			assert(g_vt.vaCreateBuffer(&g_va, ctx,
						   VAEncSequenceParameterBufferType,
						   sizeof(hseq), 1, &hseq,
						   &bufs[nb++]) == VA_STATUS_SUCCESS);
		hpic.pic_fields.bits.idr_pic_flag = want_idr ? 1 : 0;
		hpic.pic_fields.bits.coding_type = want_idr ? 1 : 2;
		hsl.slice_type = want_idr ? 2 : 1;
		assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
					   sizeof(hpic), 1, &hpic, &bufs[nb++]) == VA_STATUS_SUCCESS);
		assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncSliceParameterBufferType,
					   sizeof(hsl), 1, &hsl, &bufs[nb++]) == VA_STATUS_SUCCESS);
		assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
		assert(g_vt.vaRenderPicture(&g_va, ctx, bufs, nb) == VA_STATUS_SUCCESS);
		assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);
		assert(g_vt.vaSyncSurface(&g_va, surf) == VA_STATUS_SUCCESS);
		for (int i = 0; i < nb; i++)
			assert(g_vt.vaDestroyBuffer(&g_va, bufs[i]) == VA_STATUS_SUCCESS);

		assert(last_ctrl_snapshot.force_keyframe_count == 0);
	}
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &surf, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, hevc_cfg) == VA_STATUS_SUCCESS);
#endif
	term_ave_driver();
	assert_no_leaks();
}

static void run_one_hevc_frame(VAContextID ctx, VASurfaceID surf,
			       uint8_t expect_y, uint8_t expect_uv)
{
	VABufferID coded_id, pic_id;
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncCodedBufferType, 65536, 1, NULL,
				   &coded_id) == VA_STATUS_SUCCESS);
	VAEncPictureParameterBufferHEVC pic = {
		.coded_buf = coded_id,
		.pic_fields.bits.idr_pic_flag = 1,
	};
	assert(g_vt.vaCreateBuffer(&g_va, ctx, VAEncPictureParameterBufferType,
				   sizeof(pic), 1, &pic, &pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaBeginPicture(&g_va, ctx, surf) == VA_STATUS_SUCCESS);
	assert(g_vt.vaRenderPicture(&g_va, ctx, &pic_id, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaEndPicture(&g_va, ctx) == VA_STATUS_SUCCESS);

	VACodedBufferSegment *seg = NULL;
	assert(g_vt.vaMapBuffer(&g_va, coded_id, (void **)&seg) == VA_STATUS_SUCCESS);
	const uint8_t *bs = seg->buf;
	assert(bs[6] == V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10);
	assert(bs[28] == expect_y && bs[29] == expect_uv);
	assert(g_vt.vaUnmapBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);

	assert(g_vt.vaDestroyBuffer(&g_va, pic_id) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyBuffer(&g_va, coded_id) == VA_STATUS_SUCCESS);
}

static void test_dmabuf_mplane(void)
{
	const uint32_t w = 1920, h = 1080, aligned_h = 1088;
	const uint32_t nv12_stride = 1920;
	const uint32_t p010_stride = 3840;

	/* Part 1: kernel advertises NV12M and P010M */
	mock_advertise_mplane = true;
	init_ave_driver();

	VAConfigID cfg_h264, cfg_hevc10;
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264Main, VAEntrypointEncSlice,
				   NULL, 0, &cfg_h264) == VA_STATUS_SUCCESS);
	VAConfigAttrib hevc10_attrs[] = {
		{ .type = VAConfigAttribRTFormat, .value = VA_RT_FORMAT_YUV420_10 },
	};
	assert(g_vt.vaCreateConfig(&g_va, VAProfileHEVCMain10, VAEntrypointEncSlice,
				   hevc10_attrs, 1, &cfg_hevc10) == VA_STATUS_SUCCESS);

	/* (a) 1920x1080 NV12 with 1088-padded UV offset -> 2-plane NV12M zero-copy */
	uint32_t nv12_uv_off = nv12_stride * aligned_h;
	size_t nv12_sz = (size_t)nv12_uv_off + (size_t)nv12_stride * (aligned_h / 2u);
	int fd1 = create_mock_dmabuf(nv12_sz, NULL);
	uint8_t *p1 = mock_dmabuf_ptr(fd1, NULL);
	memset(p1, 0x31, (size_t)nv12_stride * h);
	memset(p1 + nv12_uv_off, 0x42, (size_t)nv12_stride * (h / 2u));
	VADRMPRIMESurfaceDescriptor d1 = {
		.fourcc = VA_FOURCC_NV12,
		.width = w, .height = h,
		.num_objects = 1,
		.objects = { { .fd = fd1, .size = (uint32_t)nv12_sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12, .num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, nv12_uv_off },
			.pitch = { nv12_stride, nv12_stride },
		} },
	};
	VASurfaceAttrib sa[2] = {
		{ .type = VASurfaceAttribMemoryType, .flags = VA_SURFACE_ATTRIB_SETTABLE,
		  .value = { .type = VAGenericValueTypeInteger,
			     .value.i = VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 } },
		{ .type = VASurfaceAttribExternalBufferDescriptor, .flags = VA_SURFACE_ATTRIB_SETTABLE,
		  .value = { .type = VAGenericValueTypePointer, .value.p = &d1 } },
	};
	VASurfaceID s1;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s1, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(fd1) == 0);
	VAContextID ctx;
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, (int)w, (int)h, 0, &s1, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s1, 0x31, 0x42);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	assert(last_output_pixfmt == V4L2_PIX_FMT_NV12M);
	assert(last_output_num_planes == 2);
	assert(last_dmabuf_plane_offset[0] == 0);
	assert(last_dmabuf_plane_offset[1] == nv12_uv_off);
	assert(!last_dmabuf_plane_fd_distinct);

	/* Mid-stream mismatched stride on active NV12M session -> 2-plane bounce */
	uint32_t bad_stride = nv12_stride + 128u;
	size_t bad_sz = (size_t)bad_stride * aligned_h * 3u / 2u;
	int fd_bad = create_mock_dmabuf(bad_sz, NULL);
	uint8_t *p_bad = mock_dmabuf_ptr(fd_bad, NULL);
	memset(p_bad, 0x53, (size_t)bad_stride * h);
	memset(p_bad + (size_t)bad_stride * aligned_h, 0x64, (size_t)bad_stride * (h / 2u));
	VADRMPRIMESurfaceDescriptor d_bad = {
		.fourcc = VA_FOURCC_NV12,
		.width = w, .height = h,
		.num_objects = 1,
		.objects = { { .fd = fd_bad, .size = (uint32_t)bad_sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12, .num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, bad_stride * aligned_h },
			.pitch = { bad_stride, bad_stride },
		} },
	};
	sa[1].value.value.p = &d_bad;
	VASurfaceID s_bad;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s_bad, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(fd_bad) == 0);
	run_one_h264_frame(ctx, s_bad, 0x53, 0x64);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	assert(last_output_pixfmt == V4L2_PIX_FMT_NV12M);
	assert(last_output_num_planes == 2);
	assert(last_dmabuf_plane_fd_distinct);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s_bad, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s1, 1) == VA_STATUS_SUCCESS);

	/* (b) 1920x1080 P010 with 1088-padded UV offset -> 2-plane P010M zero-copy + mid-stream P010M bounce */
	uint32_t p010_uv_off = p010_stride * aligned_h;
	size_t p010_sz = (size_t)p010_uv_off + (size_t)p010_stride * (aligned_h / 2u);
	int fd2 = create_mock_dmabuf(p010_sz, NULL);
	uint8_t *p2 = mock_dmabuf_ptr(fd2, NULL);
	memset(p2, 0x71, (size_t)p010_stride * h);
	memset(p2 + p010_uv_off, 0x82, (size_t)p010_stride * (h / 2u));
	VADRMPRIMESurfaceDescriptor d2 = {
		.fourcc = VA_FOURCC_P010,
		.width = w, .height = h,
		.num_objects = 1,
		.objects = { { .fd = fd2, .size = (uint32_t)p010_sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_P010, .num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, p010_uv_off },
			.pitch = { p010_stride, p010_stride },
		} },
	};
	sa[1].value.value.p = &d2;
	VASurfaceID s2;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420_10, w, h, &s2, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(fd2) == 0);
	assert(g_vt.vaCreateContext(&g_va, cfg_hevc10, (int)w, (int)h, 0, &s2, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_hevc_frame(ctx, s2, 0x71, 0x82);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	assert(last_output_pixfmt == V4L2_PIX_FMT_P010M);
	assert(last_output_num_planes == 2);
	assert(last_dmabuf_plane_offset[0] == 0);
	assert(last_dmabuf_plane_offset[1] == p010_uv_off);

	/* Mid-stream P010M bounce requires S_FMT(CAPTURE=HEVC) before S_FMT(OUTPUT=P010M). */
	uint32_t p010_bad_stride = p010_stride + 128u;
	size_t p010_bad_sz = (size_t)p010_bad_stride * aligned_h * 3u / 2u;
	int fd2_bad = create_mock_dmabuf(p010_bad_sz, NULL);
	uint8_t *p2_bad = mock_dmabuf_ptr(fd2_bad, NULL);
	memset(p2_bad, 0x77, (size_t)p010_bad_stride * h);
	memset(p2_bad + (size_t)p010_bad_stride * aligned_h, 0x88,
	       (size_t)p010_bad_stride * (h / 2u));
	VADRMPRIMESurfaceDescriptor d2_bad = {
		.fourcc = VA_FOURCC_P010,
		.width = w, .height = h,
		.num_objects = 1,
		.objects = { { .fd = fd2_bad, .size = (uint32_t)p010_bad_sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_P010, .num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, p010_bad_stride * aligned_h },
			.pitch = { p010_bad_stride, p010_bad_stride },
		} },
	};
	sa[1].value.value.p = &d2_bad;
	VASurfaceID s2_bad;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420_10, w, h, &s2_bad, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(fd2_bad) == 0);
	run_one_hevc_frame(ctx, s2_bad, 0x77, 0x88);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	assert(last_output_pixfmt == V4L2_PIX_FMT_P010M);
	assert(last_output_num_planes == 2);
	assert(last_dmabuf_plane_fd_distinct);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s2_bad, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s2, 1) == VA_STATUS_SUCCESS);

	/* (c) Separate 2-fd NV12 -> 2-plane NV12M zero-copy with distinct fds */
	size_t y_sz = (size_t)nv12_stride * aligned_h;
	size_t uv_sz = (size_t)nv12_stride * (aligned_h / 2u);
	int fd_y = create_mock_dmabuf(y_sz, NULL);
	int fd_uv = create_mock_dmabuf(uv_sz, NULL);
	memset(mock_dmabuf_ptr(fd_y, NULL), 0x93, y_sz);
	memset(mock_dmabuf_ptr(fd_uv, NULL), 0xa4, uv_sz);
	VADRMPRIMESurfaceDescriptor d3 = {
		.fourcc = VA_FOURCC_NV12,
		.width = w, .height = h,
		.num_objects = 2,
		.objects = {
			{ .fd = fd_y, .size = (uint32_t)y_sz, .drm_format_modifier = DRM_FORMAT_MOD_LINEAR },
			{ .fd = fd_uv, .size = (uint32_t)uv_sz, .drm_format_modifier = DRM_FORMAT_MOD_LINEAR },
		},
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12, .num_planes = 2,
			.object_index = { 0, 1 },
			.offset = { 0, 0 },
			.pitch = { nv12_stride, nv12_stride },
		} },
	};
	sa[1].value.value.p = &d3;
	VASurfaceID s3;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s3, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(fd_y) == 0 && close(fd_uv) == 0);
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, (int)w, (int)h, 0, &s3, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s3, 0x93, 0xa4);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	assert(last_output_pixfmt == V4L2_PIX_FMT_NV12M);
	assert(last_output_num_planes == 2);
	assert(last_dmabuf_plane_offset[0] == 0 && last_dmabuf_plane_offset[1] == 0);
	assert(last_dmabuf_plane_fd_distinct);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s3, 1) == VA_STATUS_SUCCESS);

	/* (d) Same-FD overlapping Y/UV planes -> rejected for NV12M, falls back to MMAP */
	uint32_t ov_uv_off = nv12_stride * (h - 4u);
	int fd_ov = create_mock_dmabuf(nv12_sz, NULL);
	uint8_t *p_ov = mock_dmabuf_ptr(fd_ov, NULL);
	memset(p_ov, 0x22, (size_t)nv12_stride * h);
	memset(p_ov + ov_uv_off, 0x33, (size_t)nv12_stride * (h / 2u));
	VADRMPRIMESurfaceDescriptor d_ov = {
		.fourcc = VA_FOURCC_NV12,
		.width = w, .height = h,
		.num_objects = 1,
		.objects = { { .fd = fd_ov, .size = (uint32_t)nv12_sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12, .num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, ov_uv_off },
			.pitch = { nv12_stride, nv12_stride },
		} },
	};
	sa[1].value.value.p = &d_ov;
	VASurfaceID s_ov;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s_ov, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(fd_ov) == 0);
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, (int)w, (int)h, 0, &s_ov, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s_ov, 0x22, 0x33);
	assert(last_output_memory == V4L2_MEMORY_MMAP);
	assert(last_output_pixfmt == V4L2_PIX_FMT_NV12);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s_ov, 1) == VA_STATUS_SUCCESS);

	/* (e) Contiguous 1920x1080 NV12 -> keeps single-plane NV12 DMABUF */
	int fd4 = create_mock_dmabuf(nv12_sz, NULL);
	uint8_t *p4 = mock_dmabuf_ptr(fd4, NULL);
	memset(p4, 0xb5, (size_t)nv12_stride * h);
	memset(p4 + (size_t)nv12_stride * h, 0xc6, (size_t)nv12_stride * (h / 2u));
	VADRMPRIMESurfaceDescriptor d4 = {
		.fourcc = VA_FOURCC_NV12,
		.width = w, .height = h,
		.num_objects = 1,
		.objects = { { .fd = fd4, .size = (uint32_t)nv12_sz,
			       .drm_format_modifier = DRM_FORMAT_MOD_LINEAR } },
		.num_layers = 1,
		.layers = { {
			.drm_format = DRM_FORMAT_NV12, .num_planes = 2,
			.object_index = { 0, 0 },
			.offset = { 0, nv12_stride * h },
			.pitch = { nv12_stride, nv12_stride },
		} },
	};
	sa[1].value.value.p = &d4;
	VASurfaceID s4;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s4, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(fd4) == 0);
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, (int)w, (int)h, 0, &s4, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s4, 0xb5, 0xc6);
	assert(last_output_memory == V4L2_MEMORY_DMABUF);
	assert(last_output_pixfmt == V4L2_PIX_FMT_NV12);
	assert(last_output_num_planes == 1);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s4, 1) == VA_STATUS_SUCCESS);

	assert(g_vt.vaDestroyConfig(&g_va, cfg_hevc10) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg_h264) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();

	/* Part 2: kernel does NOT advertise NV12M -> 1088-padded NV12 falls back to MMAP */
	mock_reset();
	mock_advertise_mplane = false;
	init_ave_driver();
	assert(g_vt.vaCreateConfig(&g_va, VAProfileH264Main, VAEntrypointEncSlice,
				   NULL, 0, &cfg_h264) == VA_STATUS_SUCCESS);
	int fd5 = create_mock_dmabuf(nv12_sz, NULL);
	uint8_t *p5 = mock_dmabuf_ptr(fd5, NULL);
	memset(p5, 0xd7, (size_t)nv12_stride * h);
	memset(p5 + nv12_uv_off, 0xe8, (size_t)nv12_stride * (h / 2u));
	d1.objects[0].fd = fd5;
	sa[1].value.value.p = &d1;
	VASurfaceID s5;
	assert(g_vt.vaCreateSurfaces2(&g_va, VA_RT_FORMAT_YUV420, w, h, &s5, 1, sa, 2) == VA_STATUS_SUCCESS);
	assert(close(fd5) == 0);
	assert(g_vt.vaCreateContext(&g_va, cfg_h264, (int)w, (int)h, 0, &s5, 1, &ctx) == VA_STATUS_SUCCESS);
	run_one_h264_frame(ctx, s5, 0xd7, 0xe8);
	assert(last_output_memory == V4L2_MEMORY_MMAP);
	assert(last_output_pixfmt == V4L2_PIX_FMT_NV12);
	assert(last_output_num_planes == 1);
	assert(g_vt.vaDestroyContext(&g_va, ctx) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroySurfaces(&g_va, &s5, 1) == VA_STATUS_SUCCESS);
	assert(g_vt.vaDestroyConfig(&g_va, cfg_h264) == VA_STATUS_SUCCESS);
	term_ave_driver();
	assert_no_leaks();
}

int main(int argc, char **argv)
{
	struct rlimit core = { 0, 0 };
	assert(setrlimit(RLIMIT_CORE, &core) == 0);
	assert(argc == 2);

	mock_reset();
	const char *t = argv[1];
	if (!strcmp(t, "discovery"))
		test_discovery();
	else if (!strcmp(t, "h264-vbr"))
		test_h264_vbr_lifecycle();
	else if (!strcmp(t, "h264-open-gop-filler"))
		test_h264_open_gop_filler();
	else if (!strcmp(t, "hevc-main-cqp"))
		test_hevc_main_cqp();
	else if (!strcmp(t, "hevc-main10-p010"))
		test_hevc_main10_p010();
	else if (!strcmp(t, "dmabuf-import"))
		test_dmabuf_import();
	else if (!strcmp(t, "multi-ave-failover"))
		test_multi_ave_failover();
	else if (!strcmp(t, "multi-ave-spread"))
		test_multi_ave_spread();
	else if (!strcmp(t, "async-two-sessions"))
		test_async_two_sessions();
	else if (!strcmp(t, "async-teardown-race"))
		test_async_teardown_race();
	else if (!strcmp(t, "error-paths"))
		test_error_paths();
	else if (!strcmp(t, "1080p-crop"))
		test_1080p_crop();
	else if (!strcmp(t, "limits"))
		test_limits();
	else if (!strcmp(t, "modifiers-prime"))
		test_modifiers_prime();
	else if (!strcmp(t, "rc-qp"))
		test_rc_qp();
	else if (!strcmp(t, "concurrency-uaf"))
		test_concurrency_uaf();
	else if (!strcmp(t, "force-keyframe-gop"))
		test_force_keyframe_gop();
	else if (!strcmp(t, "dmabuf-mplane"))
		test_dmabuf_mplane();
	else
		assert(!"unknown ave-encode test case");

	return 0;
}
