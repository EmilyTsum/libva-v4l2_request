/*
 * Hardware video encoding via V4L2 stateful mem2mem encoders (e.g. Apple AVE).
 *
 * Maps VA-API VAEntrypointEncSlice (H.264 Baseline/Main/High and HEVC
 * Main/Main10) onto a V4L2 stateful encoder's OUTPUT (raw NV12/P010) and
 * CAPTURE (coded Annex-B H.264/HEVC) queues.
 *
 * Design notes for Apple AVE (drivers/media/platform/apple/ave/):
 *  - Low-delay mode (V4L2_CID_MPEG_VIDEO_B_FRAMES = 0) gives deterministic
 *    1-to-1 frame correspondence between vaEndPicture() and VACodedBufferSegment
 *    without B-frame reordering stalls, and we advertise 0 L1 refs via
 *    VAConfigAttribEncMaxRefFrames so VA-API clients submit I+P order.
 *  - Session parameters (visible dimensions, profile, level, RC mode, GOP, QP
 *    bounds, framerate, prioritize-speed) are latched lazily on the first
 *    vaEndPicture() right before STREAMON, once sequence/misc parameter
 *    buffers have arrived.
 *  - Dynamic per-frame updates (V4L2_CID_MPEG_VIDEO_BITRATE and
 *    V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME) apply live without restarting.
 *  - Zero-copy V4L2_MEMORY_DMABUF input is used whenever the VA surface's
 *    single-plane linear DMA-BUF matches AVE's 64-byte aligned stride and
 *    tight chroma offset (offset1 == offset0 + stride * height); otherwise
 *    the luma/chroma planes are copied into AVE's MMAP OUTPUT buffer (or a
 *    reusable encoder-allocated bounce DMA-BUF if the queue is already in
 *    DMABUF mode) at the exact negotiated stride.
 *  - Blocking V4L2 encode I/O executes outside drv->api_mutex so concurrent
 *    AVD decodes and additional AVE encode contexts on the same VADisplay are
 *    never stalled.
 *  - vaEndPicture() returns with the frame queued on the engine; the coded
 *    data is collected at vaSyncSurface() on the source, vaMapBuffer() on
 *    the coded buffer, or the next picture (v4l2r_enc_finish()). One thread
 *    can so keep frames of several contexts on the engines at once.
 *  - With several encoder nodes (one per engine), each new context opens
 *    the capable node with the fewest of this display's contexts on it, so
 *    concurrent sessions run in parallel on separate engines; a single
 *    session keeps using the first capable node. A node that fails to open
 *    is skipped, and EBUSY at STREAMON fails over to the next capable node.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#define _GNU_SOURCE
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/videodev2.h>
#include <linux/v4l2-controls.h>

#include <drm_fourcc.h>

#include "v4l2_request.h"

#include <va/va_enc_h264.h>
#include <va/va_enc_hevc.h>
#include <va/va_str.h>

/* Linux 5.11 renamed the MPEG control class to the codec class; the value
 * is unchanged, so older UAPI headers use the old name. */
#ifndef V4L2_CTRL_CLASS_CODEC
#define V4L2_CTRL_CLASS_CODEC V4L2_CTRL_CLASS_MPEG
#endif

/* Apple AVE private control (drivers/media/platform/apple/ave/ave.h). */
#ifndef V4L2_CID_APPLE_AVE_PRIORITIZE_SPEED
#define V4L2_CID_APPLE_AVE_PRIORITIZE_SPEED (V4L2_CTRL_CLASS_CODEC | 0x1200)
#endif

/* First frame boots the encoder coprocessor firmware and runs a Complete
 * barrier; allow extra headroom on frame 0, then standard timeout after. */
#define V4L2R_ENC_FIRST_TIMEOUT_MS	5000
#define V4L2R_ENC_FRAME_TIMEOUT_MS	2000

/* Apple AVE kernel contract limits (ave-v4l2.c / ave-sess.c):
 *  - H.264 bitrate control ceiling is 100 Mbps; HEVC Level 5.1 caps at 40 Mbps.
 *  - HEVC coded sample area is capped at AVE_HEVC_MAX_SAMPLES (4096 * 2176). */
#define V4L2R_ENC_MIN_BITRATE		100000u
#define V4L2R_ENC_H264_MAX_BITRATE	100000000u
#define V4L2R_ENC_HEVC_MAX_BITRATE	40000000u
#define V4L2R_AVE_HEVC_MAX_SAMPLES	8912896ull

/*
 * A sequence with intra_period and intra_idr_period both 0 asks for no
 * periodic keyframes: only the first frame and the ones the client marks
 * IDR. V4L2 gives no value for that, so the session asks for the longest
 * GOP the encoder's control allows.
 */
#define V4L2R_ENC_GOP_OPEN		UINT32_MAX

#ifdef V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY
/*
 * Apple AVE constant-quality QP curve (ave_cq_qp[0..100] in ave-sess.c):
 * quality 0 -> QP 48, quality 100 -> QP 0. Used to map VA_RC_CQP / VA_RC_ICQ
 * quantizer values onto V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY.
 */
static const uint8_t ave_cq_qp[101] = {
	48, 48, 48, 48, 48, 48, 48, 48, 48, 48, 48, 47, 47, 47, 46, 46, 46, 45, 45, 44,
	44, 44, 43, 43, 43, 42, 42, 42, 41, 41, 40, 40, 40, 39, 39, 39, 38, 38, 37, 37,
	37, 36, 36, 35, 35, 35, 34, 34, 33, 33, 33, 32, 32, 31, 31, 30, 30, 29, 29, 29,
	28, 28, 27, 27, 26, 26, 25, 25, 24, 24, 23, 23, 22, 22, 21, 21, 20, 20, 19, 18,
	18, 17, 17, 16, 15, 15, 14, 13, 12, 11, 10,  9,  8,  7,  6,  5,  4,  3,  2,  1,
	 0,
};

static int32_t qp_to_ave_quality(int32_t qp)
{
	int32_t best_q = 64;
	int32_t best_diff = INT_MAX;

	if (qp <= 0)
		return 100;
	if (qp >= 48)
		return 0;

	for (int32_t q = 0; q <= 100; q++) {
		int32_t diff = abs((int32_t)ave_cq_qp[q] - qp);

		if (diff < best_diff) {
			best_diff = diff;
			best_q = q;
		}
	}

	return best_q;
}
#endif

static bool profile_is_h264(VAProfile profile)
{
	switch (profile) {
	case VAProfileH264ConstrainedBaseline:
	case VAProfileH264Main:
	case VAProfileH264High:
		return true;
	default:
		return false;
	}
}

static bool profile_is_hevc(VAProfile profile)
{
	return profile == VAProfileHEVCMain || profile == VAProfileHEVCMain10;
}

bool v4l2r_profile_may_encode(VAProfile profile)
{
	return profile_is_h264(profile) || profile_is_hevc(profile);
}

static uint32_t profile_coded_fourcc(VAProfile profile)
{
	if (profile_is_h264(profile))
		return V4L2_PIX_FMT_H264;
#ifdef V4L2_PIX_FMT_HEVC
	if (profile_is_hevc(profile))
		return V4L2_PIX_FMT_HEVC;
#endif
	return 0;
}

static uint32_t profile_raw_fourcc(VAProfile profile)
{
#if HAVE_V4L2_PIX_FMT_P010
	if (profile == VAProfileHEVCMain10)
		return V4L2_PIX_FMT_P010;
#else
	if (profile == VAProfileHEVCMain10)
		return 0;
#endif
	return V4L2_PIX_FMT_NV12;
}

static uint32_t raw_fourcc_mplane(uint32_t single_fourcc)
{
	if (single_fourcc == V4L2_PIX_FMT_NV12)
		return V4L2_PIX_FMT_NV12M;
#if HAVE_V4L2_PIX_FMT_P010
	if (single_fourcc == V4L2_PIX_FMT_P010)
		return V4L2_PIX_FMT_P010M;
#endif
	return 0;
}

static uint32_t enc_max_bitrate(const struct v4l2r_context *ctx)
{
	return profile_is_hevc(ctx->profile) ?
	       V4L2R_ENC_HEVC_MAX_BITRATE : V4L2R_ENC_H264_MAX_BITRATE;
}

static const struct v4l2r_dimensions *
encoder_dims_for_profile(const struct v4l2r_encoder *enc, VAProfile profile)
{
	return profile_is_hevc(profile) ? &enc->hevc_dims : &enc->h264_dims;
}

static bool encoder_supports_profile(const struct v4l2r_encoder *enc,
				     VAProfile profile)
{
	if (profile_is_h264(profile))
		return enc->h264;
	if (profile == VAProfileHEVCMain)
		return enc->hevc;
	if (profile == VAProfileHEVCMain10)
		return enc->hevc && enc->hevc_10bit;
	return false;
}

static bool encoder_supports_dims(const struct v4l2r_encoder *enc,
				  VAProfile profile, uint32_t w, uint32_t h)
{
	const struct v4l2r_dimensions *d = encoder_dims_for_profile(enc, profile);

	/* 4:2:0 stateful encoders require even width and height. */
	if (!w || !h || (w & 1u) || (h & 1u))
		return false;
	if (w < d->min_width || w > d->max_width ||
	    h < d->min_height || h > d->max_height)
		return false;

	/* Apple AVE HEVC caps Level 5.1 / ave_clamp_size() at 8912896 luma
	 * samples (ALIGN(w, 16) * ALIGN(h, 16) <= 4096 * 2176). Keeping
	 * max_height at 2304 allows narrower tall modes such as 3456x2234
	 * while rejecting 4096x2304 up front instead of silently clamping. */
	if (profile_is_hevc(profile) && enc->is_ave) {
		uint64_t aw = ((uint64_t)w + 15u) & ~15ull;
		uint64_t ah = ((uint64_t)h + 15u) & ~15ull;

		if (aw * ah > V4L2R_AVE_HEVC_MAX_SAMPLES)
			return false;
	}

	return true;
}

/*
 * The capable encoder node with the fewest of this display's encode
 * contexts on it, skipping the nodes in @skip (a bitmask of indices).
 * Ties go to the lowest index, so a lone session keeps the first capable
 * node. Returns -1 when no node is left.
 */
_Static_assert(V4L2R_MAX_ENCODERS <= 32, "skip mask holds one bit per node");

static int enc_pick_instance(struct v4l2r_driver *drv, VAProfile profile,
			     uint32_t w, uint32_t h, uint32_t skip)
{
	unsigned int best_load = UINT_MAX;
	int best = -1;

	for (unsigned int i = 0; i < drv->nb_encoders; i++) {
		const struct v4l2r_encoder *e = &drv->encoders[i];
		unsigned int load;

		if (skip & (1u << i))
			continue;
		if (!encoder_supports_profile(e, profile) ||
		    !encoder_supports_dims(e, profile, w, h))
			continue;
		load = atomic_load(&e->sessions);
		if (load < best_load) {
			best_load = load;
			best = (int)i;
		}
	}
	return best;
}

/* Open encoder node @index for @enc and count the session on it. */
static int enc_open_instance(struct v4l2r_driver *drv, struct v4l2r_enc *enc,
			     unsigned int index)
{
	int fd = open(drv->encoders[index].video_path,
		      O_RDWR | O_NONBLOCK | O_CLOEXEC);

	if (fd < 0)
		return -errno;
	enc->fd = fd;
	enc->encoder_index = index;
	enc->mplane = drv->encoders[index].mplane;
	atomic_fetch_add(&drv->encoders[index].sessions, 1);
	return 0;
}

bool v4l2r_encoder_supports_profile(struct v4l2r_driver *drv, VAProfile profile)
{
	for (unsigned int i = 0; i < drv->nb_encoders; i++) {
		if (encoder_supports_profile(&drv->encoders[i], profile))
			return true;
	}
	return false;
}

/* --- device enumeration --- */

static bool enum_has_format(int fd, enum v4l2_buf_type type, uint32_t fourcc)
{
	struct v4l2_fmtdesc desc = { .type = type };

	while (ioctl(fd, VIDIOC_ENUM_FMT, &desc) == 0) {
		if (desc.pixelformat == fourcc)
			return true;
		desc.index++;
	}
	return false;
}

static uint32_t probe_rc_modes(int fd)
{
	struct v4l2_query_ext_ctrl qctrl = {
		.id = V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
	};
	uint32_t modes = 0;

	if (ioctl(fd, VIDIOC_QUERY_EXT_CTRL, &qctrl) < 0)
		return VA_RC_CQP | VA_RC_CBR | VA_RC_VBR;

	for (int64_t idx = qctrl.minimum; idx <= qctrl.maximum && idx <= 8; idx++) {
		struct v4l2_querymenu menu = {
			.id = V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			.index = (uint32_t)idx,
		};

		if (ioctl(fd, VIDIOC_QUERYMENU, &menu) < 0)
			continue;
		switch (idx) {
		case V4L2_MPEG_VIDEO_BITRATE_MODE_VBR:
			modes |= VA_RC_VBR;
			break;
		case V4L2_MPEG_VIDEO_BITRATE_MODE_CBR:
			modes |= VA_RC_CBR;
			break;
#ifdef V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY
		case V4L2_MPEG_VIDEO_BITRATE_MODE_CQ:
			modes |= VA_RC_CQP | VA_RC_ICQ;
			break;
#endif
		default:
			break;
		}
	}

	return modes ? modes : (VA_RC_CQP | VA_RC_CBR | VA_RC_VBR);
}

static bool probe_hevc_main10(int fd, bool mplane)
{
#if HAVE_V4L2_PIX_FMT_P010 && defined(V4L2_PIX_FMT_HEVC)
	enum v4l2_buf_type cap_type = mplane ?
		V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
		V4L2_BUF_TYPE_VIDEO_CAPTURE;
	enum v4l2_buf_type out_type = mplane ?
		V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE :
		V4L2_BUF_TYPE_VIDEO_OUTPUT;
	struct v4l2_format fmt = { .type = cap_type };

	if (mplane) {
		fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_HEVC;
		fmt.fmt.pix_mp.width = 1920;
		fmt.fmt.pix_mp.height = 1080;
		fmt.fmt.pix_mp.num_planes = 1;
	} else {
		fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_HEVC;
		fmt.fmt.pix.width = 1920;
		fmt.fmt.pix.height = 1080;
	}
	if (ioctl(fd, VIDIOC_S_FMT, &fmt) < 0 ||
	    v4l2r_format_pixelformat(&fmt) != V4L2_PIX_FMT_HEVC)
		return false;

	if (!enum_has_format(fd, out_type, V4L2_PIX_FMT_P010))
		return false;

#ifdef V4L2_CID_MPEG_VIDEO_HEVC_PROFILE
	struct v4l2_querymenu menu = {
		.id = V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
		.index = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10,
	};
	if (ioctl(fd, VIDIOC_QUERYMENU, &menu) < 0 && errno != ENOTTY)
		return false;
#endif
	return true;
#else
	(void)fd;
	(void)mplane;
	return false;
#endif
}

static void probe_framesizes(int fd, uint32_t fourcc,
			     struct v4l2r_dimensions *dims)
{
	struct v4l2_frmsizeenum fs = { .pixel_format = fourcc };

	*dims = (struct v4l2r_dimensions){ 320, 240, 4096, 2304 };
	if (ioctl(fd, VIDIOC_ENUM_FRAMESIZES, &fs) < 0)
		return;

	if (fs.type == V4L2_FRMSIZE_TYPE_STEPWISE ||
	    fs.type == V4L2_FRMSIZE_TYPE_CONTINUOUS) {
		dims->min_width = fs.stepwise.min_width;
		dims->min_height = fs.stepwise.min_height;
		dims->max_width = fs.stepwise.max_width;
		dims->max_height = fs.stepwise.max_height;
	} else if (fs.type == V4L2_FRMSIZE_TYPE_DISCRETE) {
		uint32_t min_w = fs.discrete.width, max_w = fs.discrete.width;
		uint32_t min_h = fs.discrete.height, max_h = fs.discrete.height;

		while (++fs.index && ioctl(fd, VIDIOC_ENUM_FRAMESIZES, &fs) == 0) {
			if (fs.discrete.width < min_w) min_w = fs.discrete.width;
			if (fs.discrete.width > max_w) max_w = fs.discrete.width;
			if (fs.discrete.height < min_h) min_h = fs.discrete.height;
			if (fs.discrete.height > max_h) max_h = fs.discrete.height;
		}
		*dims = (struct v4l2r_dimensions){ min_w, min_h, max_w, max_h };
	}
}

static bool video_device_is_encoder(const char *path,
				    struct v4l2r_encoder *enc)
{
	struct v4l2_capability cap = {0};
	struct v4l2_fmtdesc desc = {0};
	struct v4l2_query_ext_ctrl qspeed = {
		.id = V4L2_CID_APPLE_AVE_PRIORITIZE_SPEED,
	};
	unsigned int caps;
	enum v4l2_buf_type cap_type, out_type;
	int fd;

	fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (fd < 0)
		return false;

	if (ioctl(fd, VIDIOC_QUERYCAP, &cap) < 0)
		goto fail;

	caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ?
	       cap.device_caps : cap.capabilities;
	if (!(caps & V4L2_CAP_STREAMING))
		goto fail;

	memset(enc, 0, sizeof(*enc));
	if (caps & V4L2_CAP_VIDEO_M2M_MPLANE) {
		enc->mplane = true;
		cap_type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		out_type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	} else if (caps & V4L2_CAP_VIDEO_M2M) {
		enc->mplane = false;
		cap_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		out_type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	} else {
		goto fail;
	}

	/* Stateful encoders output compressed H.264/HEVC on CAPTURE and accept
	 * raw NV12 (and optionally P010) on OUTPUT. This cleanly excludes AVD
	 * decoders (raw CAPTURE), AVE MCTF (raw CAPTURE) and converters. */
	desc.type = cap_type;
	while (ioctl(fd, VIDIOC_ENUM_FMT, &desc) == 0 &&
	       enc->nb_coded_formats < V4L2R_MAX_PIXELFORMATS) {
		if (desc.pixelformat == V4L2_PIX_FMT_H264) {
			enc->h264 = true;
			enc->coded_formats[enc->nb_coded_formats++] =
				desc.pixelformat;
		}
#ifdef V4L2_PIX_FMT_HEVC
		else if (desc.pixelformat == V4L2_PIX_FMT_HEVC) {
			enc->hevc = true;
			enc->coded_formats[enc->nb_coded_formats++] =
				desc.pixelformat;
		}
#endif
		desc.index++;
	}

	if (!enc->h264 && !enc->hevc)
		goto fail;

	if (!enum_has_format(fd, out_type, V4L2_PIX_FMT_NV12))
		goto fail;

	if (enc->hevc)
		enc->hevc_10bit = probe_hevc_main10(fd, enc->mplane);

	enc->rc_modes = probe_rc_modes(fd);
	enc->has_prioritize_speed =
		ioctl(fd, VIDIOC_QUERY_EXT_CTRL, &qspeed) == 0;
	if (enc->h264)
		probe_framesizes(fd, V4L2_PIX_FMT_H264, &enc->h264_dims);
#ifdef V4L2_PIX_FMT_HEVC
	if (enc->hevc)
		probe_framesizes(fd, V4L2_PIX_FMT_HEVC, &enc->hevc_dims);
#endif

	snprintf(enc->video_path, sizeof(enc->video_path), "%s", path);
	snprintf(enc->driver, sizeof(enc->driver), "%s", (const char *)cap.driver);
	snprintf(enc->card, sizeof(enc->card), "%s", (const char *)cap.card);
	enc->is_ave = !strcmp(enc->driver, "apple-ave");

	close(fd);
	return true;

fail:
	close(fd);
	return false;
}

static bool path_is_decoder(const struct v4l2r_driver *drv, const char *path)
{
	for (unsigned int i = 0; i < drv->nb_decoders; i++) {
		if (!strcmp(drv->decoders[i].video_path, path))
			return true;
	}
	return false;
}

/*
 * Pre-filter /dev/videoN via sysfs before opening O_RDWR so cameras, USB
 * webcams, Apple ISP capture nodes, AVE MCTF, and stateless decoders are never
 * opened during encoder discovery. Falls back to opening if sysfs is absent.
 */
static bool sysfs_may_be_encoder(int video_idx)
{
	char path[96];
	char buf[128];
	ssize_t n;
	int fd;

	snprintf(path, sizeof(path),
		 "/sys/class/video4linux/video%d/device/subsystem", video_idx);
	n = readlink(path, buf, sizeof(buf) - 1);
	if (n > 0) {
		const char *base;

		buf[n] = '\0';
		base = strrchr(buf, '/');
		base = base ? base + 1 : buf;
		if (!strcmp(base, "usb"))
			return false;
	}

	snprintf(path, sizeof(path),
		 "/sys/class/video4linux/video%d/name", video_idx);
	fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		return true;

	n = read(fd, buf, sizeof(buf) - 1);
	close(fd);
	if (n <= 0)
		return true;

	buf[n] = '\0';
	for (ssize_t i = 0; i < n; i++)
		buf[i] = (char)tolower((unsigned char)buf[i]);

	if (strstr(buf, "mctf") || strstr(buf, "isp") ||
	    strstr(buf, "camera") || strstr(buf, "webcam") ||
	    strstr(buf, "decode") || strstr(buf, "-dec") ||
	    strstr(buf, "_dec") || strstr(buf, "scaler") ||
	    strstr(buf, "rga"))
		return false;

	return strstr(buf, "enc") || strstr(buf, "ave") ||
	       strstr(buf, "vicodec") || strstr(buf, "coda") ||
	       strstr(buf, "mfc") || strstr(buf, "vpu") ||
	       strstr(buf, "codec");
}

static void enumerate_encoders(struct v4l2r_driver *drv)
{
	const char *env_path;

	if (getenv("V4L2R_NO_ENCODE"))
		return;

	env_path = getenv("LIBVA_V4L2_ENCODER_PATH");
	if (env_path && *env_path) {
		const char *p = env_path;

		while (*p && drv->nb_encoders < V4L2R_MAX_ENCODERS) {
			const char *colon = strchr(p, ':');
			char path[256];
			size_t len = colon ? (size_t)(colon - p) : strlen(p);

			if (len > 0 && len < sizeof(path)) {
				memcpy(path, p, len);
				path[len] = '\0';
				if (video_device_is_encoder(path,
						&drv->encoders[drv->nb_encoders]))
					drv->nb_encoders++;
			}
			if (!colon)
				break;
			p = colon + 1;
		}
		return;
	}

	for (int i = 0; i < 64 && drv->nb_encoders < V4L2R_MAX_ENCODERS; i++) {
		char path[32];

		snprintf(path, sizeof(path), "/dev/video%d", i);
		if (access(path, F_OK) < 0 || path_is_decoder(drv, path) ||
		    !sysfs_may_be_encoder(i))
			continue;

		if (video_device_is_encoder(path, &drv->encoders[drv->nb_encoders]))
			drv->nb_encoders++;
	}
}

/*
 * Probe stateful encoders on first use (or at init when no decoder exists).
 * Pure decode processes never open /dev/video* encoder nodes.
 */
void v4l2r_ensure_encoders(struct v4l2r_driver *drv)
{
	bool logged = false;
	unsigned int found = 0;

	pthread_mutex_lock(&drv->mutex);
	if (!drv->encoders_probed) {
		enumerate_encoders(drv);
		drv->encoders_probed = true;
		found = drv->nb_encoders;
		logged = found > 0;
	}
	pthread_mutex_unlock(&drv->mutex);

	if (logged) {
		v4l2r_diag(NULL, V4L2R_DIAG_LEVEL_INFO, V4L2R_DIAG_INFO,
			   "encoder-detect", 0,
			   "detected %u stateful V4L2 encoder%s",
			   found, found == 1 ? "" : "s");
	}
}

/* --- config attributes & dimensions --- */

uint32_t v4l2r_enc_rc_modes(struct v4l2r_driver *drv, VAProfile profile)
{
	uint32_t modes = 0;

	for (unsigned int i = 0; i < drv->nb_encoders; i++) {
		if (encoder_supports_profile(&drv->encoders[i], profile))
			modes |= drv->encoders[i].rc_modes;
	}
	return modes;
}

VAStatus v4l2r_enc_config_dimensions(struct v4l2r_driver *drv,
				     const struct v4l2r_config *config,
				     struct v4l2r_dimensions *bounds)
{
	v4l2r_ensure_encoders(drv);
	*bounds = (struct v4l2r_dimensions){0};

	for (unsigned int i = 0; i < drv->nb_encoders; i++) {
		const struct v4l2r_encoder *enc = &drv->encoders[i];
		const struct v4l2r_dimensions *d;

		if (!encoder_supports_profile(enc, config->profile))
			continue;
		d = encoder_dims_for_profile(enc, config->profile);
		if (!bounds->min_width || d->min_width < bounds->min_width)
			bounds->min_width = d->min_width;
		if (!bounds->min_height || d->min_height < bounds->min_height)
			bounds->min_height = d->min_height;
		if (d->max_width > bounds->max_width)
			bounds->max_width = d->max_width;
		if (d->max_height > bounds->max_height)
			bounds->max_height = d->max_height;
	}

	return bounds->min_width ? VA_STATUS_SUCCESS :
				   VA_STATUS_ERROR_OPERATION_FAILED;
}

VAStatus v4l2r_enc_get_config_attributes(struct v4l2r_driver *drv,
					 VAProfile profile,
					 VAConfigAttrib *attrib_list,
					 int num_attribs)
{
	struct v4l2r_config tmp = {
		.profile = profile,
		.entrypoint = VAEntrypointEncSlice,
	};
	struct v4l2r_dimensions dims = { 320, 240, 4096, 2304 };
	uint32_t rc_modes;
	bool has_speed = false;

	v4l2r_ensure_encoders(drv);
	rc_modes = v4l2r_enc_rc_modes(drv, profile);

	if (!v4l2r_encoder_supports_profile(drv, profile)) {
		for (int i = 0; i < num_attribs; i++)
			attrib_list[i].value = VA_ATTRIB_NOT_SUPPORTED;
		return VA_STATUS_SUCCESS;
	}

	v4l2r_enc_config_dimensions(drv, &tmp, &dims);
	for (unsigned int i = 0; i < drv->nb_encoders; i++) {
		if (encoder_supports_profile(&drv->encoders[i], profile) &&
		    drv->encoders[i].has_prioritize_speed)
			has_speed = true;
	}

	for (int i = 0; i < num_attribs; i++) {
		switch (attrib_list[i].type) {
		case VAConfigAttribRTFormat:
			attrib_list[i].value =
				profile == VAProfileHEVCMain10 ?
				VA_RT_FORMAT_YUV420_10 : VA_RT_FORMAT_YUV420;
			break;
		case VAConfigAttribRateControl:
			attrib_list[i].value = rc_modes;
			break;
		case VAConfigAttribEncPackedHeaders:
			/*
			 * Stateful V4L2 M2M encoders generate VPS/SPS/PPS and
			 * slice headers in firmware with hardware-fixed syntax
			 * (e.g. Apple AVE uses log2_max_pic_order_cnt_lsb_minus4=7
			 * and 4 low-delay short-term RPS sets on HEVC, and
			 * pic_order_cnt_type=2 / log2_max_frame_num_minus4=0 on
			 * H.264). Advertising VA_ENC_PACKED_HEADER_SEQUENCE would
			 * let clients synthesize mismatched extradata/avcC/hvcC;
			 * keeping VA_ENC_PACKED_HEADER_NONE with
			 * HEADER_MODE_JOINED_WITH_1ST_FRAME ensures MP4/OBS/Annex-B
			 * consumers always receive AVE's own parameter sets.
			 */
			attrib_list[i].value = VA_ENC_PACKED_HEADER_NONE;
			break;
		case VAConfigAttribEncInterlaced:
			attrib_list[i].value = VA_ENC_INTERLACED_NONE;
			break;
		case VAConfigAttribEncMaxRefFrames:
			/* L0 = 1, L1 = 0: low-delay I+P (no B-frame reorder). */
			attrib_list[i].value = 1;
			break;
		case VAConfigAttribEncMaxSlices:
			attrib_list[i].value = 1;
			break;
		case VAConfigAttribEncSliceStructure:
			attrib_list[i].value =
				VA_ENC_SLICE_STRUCTURE_ARBITRARY_MACROBLOCKS;
			break;
		case VAConfigAttribEncQualityRange:
			attrib_list[i].value = has_speed ? 2 : 1;
			break;
		case VAConfigAttribMaxPictureWidth:
			attrib_list[i].value = dims.max_width;
			break;
		case VAConfigAttribMaxPictureHeight:
			attrib_list[i].value = dims.max_height;
			break;
#if HAVE_VA_ENC_HEVC_FEATURES
		case VAConfigAttribEncHEVCFeatures:
			if (profile_is_hevc(profile)) {
				VAConfigAttribValEncHEVCFeatures f = {0};

				/* Match Apple AVE firmware (ave-writer.c):
				 * SAO and strong intra smoothing enabled;
				 * temporal MVP and CU QP delta disabled. */
				f.bits.sao = VA_FEATURE_SUPPORTED;
				f.bits.temporal_mvp = VA_FEATURE_NOT_SUPPORTED;
				f.bits.strong_intra_smoothing = VA_FEATURE_SUPPORTED;
				f.bits.cu_qp_delta = VA_FEATURE_NOT_SUPPORTED;
				attrib_list[i].value = f.value;
			} else {
				attrib_list[i].value = VA_ATTRIB_NOT_SUPPORTED;
			}
			break;
		case VAConfigAttribEncHEVCBlockSizes:
			if (profile_is_hevc(profile)) {
				VAConfigAttribValEncHEVCBlockSizes b = {0};

				/* Match Apple AVE firmware (ave-writer.c):
				 * CTU 32, min CB 8, TU 4..32, depth inter=1, intra=0. */
				b.bits.log2_max_coding_tree_block_size_minus3 = 2; /* 32 */
				b.bits.log2_min_coding_tree_block_size_minus3 = 2; /* 32 */
				b.bits.log2_min_luma_coding_block_size_minus3 = 0; /* 8 */
				b.bits.log2_max_luma_transform_block_size_minus2 = 3; /* 32 */
				b.bits.log2_min_luma_transform_block_size_minus2 = 0; /* 4 */
				b.bits.max_max_transform_hierarchy_depth_inter = 1;
				b.bits.max_max_transform_hierarchy_depth_intra = 0;
				attrib_list[i].value = b.value;
			} else {
				attrib_list[i].value = VA_ATTRIB_NOT_SUPPORTED;
			}
			break;
#endif
		default:
			attrib_list[i].value = VA_ATTRIB_NOT_SUPPORTED;
			break;
		}
	}

	return VA_STATUS_SUCCESS;
}

/* --- V4L2 control helpers --- */

static int enc_set_ctrl(int fd, uint32_t id, int32_t value)
{
	struct v4l2_control ctrl = {
		.id = id,
		.value = value,
	};

	return ioctl(fd, VIDIOC_S_CTRL, &ctrl) < 0 ? -errno : 0;
}

static int32_t map_h264_level(uint8_t level_idc)
{
	switch (level_idc) {
	case 10: return V4L2_MPEG_VIDEO_H264_LEVEL_1_0;
	case 11: return V4L2_MPEG_VIDEO_H264_LEVEL_1_1;
	case 12: return V4L2_MPEG_VIDEO_H264_LEVEL_1_2;
	case 13: return V4L2_MPEG_VIDEO_H264_LEVEL_1_3;
	case 20: return V4L2_MPEG_VIDEO_H264_LEVEL_2_0;
	case 21: return V4L2_MPEG_VIDEO_H264_LEVEL_2_1;
	case 22: return V4L2_MPEG_VIDEO_H264_LEVEL_2_2;
	case 30: return V4L2_MPEG_VIDEO_H264_LEVEL_3_0;
	case 31: return V4L2_MPEG_VIDEO_H264_LEVEL_3_1;
	case 32: return V4L2_MPEG_VIDEO_H264_LEVEL_3_2;
	case 40: return V4L2_MPEG_VIDEO_H264_LEVEL_4_0;
	case 41: return V4L2_MPEG_VIDEO_H264_LEVEL_4_1;
	case 42: return V4L2_MPEG_VIDEO_H264_LEVEL_4_2;
	case 50: return V4L2_MPEG_VIDEO_H264_LEVEL_5_0;
	case 51: return V4L2_MPEG_VIDEO_H264_LEVEL_5_1;
#if HAVE_V4L2_MPEG_VIDEO_H264_LEVEL_5_2
	case 52: return V4L2_MPEG_VIDEO_H264_LEVEL_5_2;
#define V4L2R_ENC_H264_LEVEL_MAX	V4L2_MPEG_VIDEO_H264_LEVEL_5_2
#else
#define V4L2R_ENC_H264_LEVEL_MAX	V4L2_MPEG_VIDEO_H264_LEVEL_5_1
#endif
	default:
		return level_idc > 51 ? V4L2R_ENC_H264_LEVEL_MAX :
					V4L2_MPEG_VIDEO_H264_LEVEL_1_0;
	}
}

#ifdef V4L2_CID_MPEG_VIDEO_HEVC_LEVEL
static int32_t map_hevc_level(uint8_t general_level_idc)
{
	switch (general_level_idc) {
	case 30:  return V4L2_MPEG_VIDEO_HEVC_LEVEL_1;
	case 60:  return V4L2_MPEG_VIDEO_HEVC_LEVEL_2;
	case 63:  return V4L2_MPEG_VIDEO_HEVC_LEVEL_2_1;
	case 90:  return V4L2_MPEG_VIDEO_HEVC_LEVEL_3;
	case 93:  return V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1;
	case 120: return V4L2_MPEG_VIDEO_HEVC_LEVEL_4;
	case 123: return V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1;
	case 150: return V4L2_MPEG_VIDEO_HEVC_LEVEL_5;
	case 153: return V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1;
	default:
		return general_level_idc > 153 ? V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1 :
						 V4L2_MPEG_VIDEO_HEVC_LEVEL_1;
	}
}
#endif

static uint32_t clamp_u32(uint32_t v, uint32_t lo, uint32_t hi)
{
	if (v < lo)
		return lo;
	if (v > hi)
		return hi;
	return v;
}

static void enc_free_dmabuf_bounce(struct v4l2r_enc *enc)
{
	for (unsigned int p = 0; p < 2; p++) {
		if (enc->dmabuf_bounce[p].addr) {
			munmap(enc->dmabuf_bounce[p].addr,
			       enc->dmabuf_bounce[p].size);
			enc->dmabuf_bounce[p].addr = NULL;
		}
		enc->dmabuf_bounce[p].size = 0;
		enc->dmabuf_bounce[p].offset = 0;
		if (enc->dmabuf_bounce_fd[p] >= 0) {
			close(enc->dmabuf_bounce_fd[p]);
			enc->dmabuf_bounce_fd[p] = -1;
		}
	}
}

static void enc_unmap_queues(struct v4l2r_enc *enc)
{
	for (unsigned int i = 0; i < enc->nb_out_bufs; i++) {
		if (enc->out_bufs[i].addr) {
			munmap(enc->out_bufs[i].addr, enc->out_bufs[i].size);
			enc->out_bufs[i].addr = NULL;
		}
		enc->out_bufs[i].size = 0;
	}
	enc->nb_out_bufs = 0;
	enc->next_out_buf = 0;

	for (unsigned int i = 0; i < enc->nb_cap_bufs; i++) {
		if (enc->cap_bufs[i].addr) {
			munmap(enc->cap_bufs[i].addr, enc->cap_bufs[i].size);
			enc->cap_bufs[i].addr = NULL;
		}
		enc->cap_bufs[i].size = 0;
	}
	enc->nb_cap_bufs = 0;
	enc->next_cap_buf = 0;
}

static void enc_stop_and_close(struct v4l2r_driver *drv,
			       struct v4l2r_enc *enc)
{
	if (enc->fd >= 0 && enc->streaming) {
		enum v4l2_buf_type out_type = enc->output_format.type;
		enum v4l2_buf_type cap_type = enc->capture_format.type;

		ioctl(enc->fd, VIDIOC_STREAMOFF, &out_type);
		ioctl(enc->fd, VIDIOC_STREAMOFF, &cap_type);
	}
	enc->streaming = false;
	enc->output_two_plane = false;
	enc->last_applied_bitrate = 0;
	enc->last_rejected_bitrate = 0;
	enc->bitrate_unsupported = false;
	enc->applied_gop_size = 0;
	enc->force_keyframe_unsupported = false;
	enc->gop_phase_shifted = false;
	enc_unmap_queues(enc);
	enc_free_dmabuf_bounce(enc);
	if (enc->fd >= 0) {
		close(enc->fd);
		enc->fd = -1;
		atomic_fetch_sub(&drv->encoders[enc->encoder_index].sessions, 1);
	}
}

/* --- context lifecycle --- */

VAStatus v4l2r_enc_create(struct v4l2r_context *ctx,
			  const struct v4l2r_config *config)
{
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2r_enc *enc;
	uint32_t coded_fourcc = profile_coded_fourcc(config->profile);
	uint32_t raw_fourcc = profile_raw_fourcc(config->profile);
	int found = -1;

	if (!coded_fourcc || !raw_fourcc)
		return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;

	v4l2r_ensure_encoders(drv);

	found = enc_pick_instance(drv, config->profile, ctx->picture_width,
				  ctx->picture_height, 0);
	if (found < 0) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_UNSUPPORTED,
			   "enc-create", 0,
			   "no V4L2 encoder for %s at %ux%u",
			   vaProfileStr(config->profile),
			   ctx->picture_width, ctx->picture_height);
		return VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED;
	}

	enc = calloc(1, sizeof(*enc));
	if (!enc)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;

	/* Open the least-loaded capable node; one that fails to open (removed,
	 * or its engine offline) is skipped for the next one. */
	for (uint32_t skip = 0; found >= 0;
	     found = enc_pick_instance(drv, config->profile,
				       ctx->picture_width,
				       ctx->picture_height, skip)) {
		int err = enc_open_instance(drv, enc, (unsigned int)found);

		if (err == 0)
			break;
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_WARNING,
			   v4l2r_diag_errno_category(err), "enc-open", err,
			   "failed to open encoder %s: %s",
			   drv->encoders[found].video_path, strerror(-err));
		skip |= 1u << found;
	}
	if (found < 0) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_UNSUPPORTED,
			   "enc-create", 0,
			   "no V4L2 encoder for %s at %ux%u could be opened",
			   vaProfileStr(config->profile),
			   ctx->picture_width, ctx->picture_height);
		free(enc);
		return VA_STATUS_ERROR_OPERATION_FAILED;
	}

	pthread_cond_init(&enc->io_cond, NULL);
	enc->coded_fourcc = coded_fourcc;
	enc->raw_fourcc = raw_fourcc;
	enc->rc_mode = config->rc_mode;
	if (!enc->rc_mode) {
		uint32_t supported = drv->encoders[found].rc_modes;

		if (supported & VA_RC_VBR)
			enc->rc_mode = VA_RC_VBR;
		else if (supported & VA_RC_CQP)
			enc->rc_mode = VA_RC_CQP;
		else if (supported & VA_RC_CBR)
			enc->rc_mode = VA_RC_CBR;
		else
			enc->rc_mode = VA_RC_VBR;
	}
	enc->width = ctx->picture_width;
	enc->height = ctx->picture_height;
	enc->fps_num = 30;
	enc->fps_den = 1;
	enc->gop_size = 30;
	enc->bitrate = 4000000;
	enc->cqp_qp = -1;
	enc->pic_init_qp = -1;
	enc->coded_buf_id = VA_INVALID_ID;
	enc->dmabuf_bounce_fd[0] = -1;
	enc->dmabuf_bounce_fd[1] = -1;

	ctx->enc = enc;
	v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_INFO, V4L2R_DIAG_INFO, "enc-create", 0,
		   "encoding %s (%ux%u, rc 0x%x) via %s [%s]",
		   vaProfileStr(config->profile), enc->width, enc->height,
		   enc->rc_mode, drv->encoders[found].video_path,
		   drv->encoders[found].card);

	return VA_STATUS_SUCCESS;
}

static void enc_clear_pending(struct v4l2r_context *ctx);

void v4l2r_enc_destroy(struct v4l2r_context *ctx)
{
	struct v4l2r_enc *enc = ctx->enc;

	if (!enc)
		return;

	/* STREAMOFF below cancels a frame still queued on the engine. */
	enc_clear_pending(ctx);
	enc_stop_and_close(ctx->drv, enc);
	pthread_cond_destroy(&enc->io_cond);
	free(enc);
	ctx->enc = NULL;
}

/* --- VA picture lifecycle --- */

VAStatus v4l2r_enc_begin_picture(struct v4l2r_context *ctx,
				 struct v4l2r_surface *src)
{
	struct v4l2r_enc *enc = ctx->enc;

	/* The BeginPicture wrapper collected this context's last frame (one
	 * frame in flight per context); only a failed session stops this one. */
	if (enc->failed)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	ctx->pic.target = src;
	ctx->in_picture = true;

	enc->src_surface = src;
	enc->coded_buf_id = VA_INVALID_ID;
	enc->have_pic_param = false;
	enc->force_keyframe = false;
	enc->idr_requested = false;
	enc->last_picture = 0;
	enc->pic_init_qp = -1;
	enc->slice_qp_delta = 0;
	enc->have_slice_qp_delta = false;

	return VA_STATUS_SUCCESS;
}

static VAStatus enc_parse_misc_param(struct v4l2r_context *ctx,
				     const struct v4l2r_buffer *buf)
{
	struct v4l2r_enc *enc = ctx->enc;
	const VAEncMiscParameterBuffer *misc;
	size_t bytes = v4l2r_buffer_bytes(buf);
	size_t data_bytes;

	if (bytes < sizeof(*misc))
		return VA_STATUS_ERROR_INVALID_BUFFER;
	misc = buf->data;
	data_bytes = bytes - sizeof(*misc);

	switch (misc->type) {
	case VAEncMiscParameterTypeRateControl: {
		VAEncMiscParameterRateControl rc;

		if (data_bytes < sizeof(rc))
			return VA_STATUS_ERROR_INVALID_BUFFER;
		memcpy(&rc, misc->data, sizeof(rc));

		if (rc.bits_per_second) {
			uint32_t max_br = enc_max_bitrate(ctx);
			uint32_t max_peak = max_br * 2u;

			enc->have_rc_bitrate = true;
			if (enc->rc_mode == VA_RC_VBR &&
			    rc.target_percentage > 0 &&
			    rc.target_percentage <= 100) {
				uint64_t avg = ((uint64_t)rc.bits_per_second *
						rc.target_percentage) / 100;
				enc->bitrate = clamp_u32(
					(uint32_t)(avg > UINT32_MAX ? UINT32_MAX : avg),
					V4L2R_ENC_MIN_BITRATE, max_br);
				enc->bitrate_peak = clamp_u32(
					rc.bits_per_second, enc->bitrate,
					max_peak);
			} else {
				enc->bitrate = clamp_u32(
					rc.bits_per_second,
					V4L2R_ENC_MIN_BITRATE, max_br);
				enc->bitrate_peak = 0;
			}
		}
		enc->drop_filler = rc.rc_flags.bits.disable_bit_stuffing;
		if (rc.min_qp)
			enc->min_qp = clamp_u32(rc.min_qp, 0, 51);
		if (rc.max_qp)
			enc->max_qp = clamp_u32(rc.max_qp, 0, 51);
		if (enc->rc_mode == VA_RC_ICQ) {
			uint32_t qf = rc.quality_factor ? rc.quality_factor :
				      rc.ICQ_quality_factor;
			if (qf)
				enc->cqp_qp = (int32_t)clamp_u32(qf, 0, 51);
		} else if (enc->rc_mode == VA_RC_CQP && rc.initial_qp) {
			enc->cqp_qp = (int32_t)clamp_u32(rc.initial_qp, 0, 51);
		}
		break;
	}
	case VAEncMiscParameterTypeFrameRate: {
		VAEncMiscParameterFrameRate fr;
		uint32_t num, den;

		if (data_bytes < sizeof(fr))
			return VA_STATUS_ERROR_INVALID_BUFFER;
		memcpy(&fr, misc->data, sizeof(fr));
		num = fr.framerate & 0xffffu;
		den = (fr.framerate >> 16) & 0xffffu;
		if (!den)
			den = 1;
		if (num) {
			enc->fps_num = num;
			enc->fps_den = den;
		}
		break;
	}
	case VAEncMiscParameterTypeQualityLevel: {
		VAEncMiscParameterBufferQualityLevel ql;

		if (data_bytes < sizeof(ql))
			return VA_STATUS_ERROR_INVALID_BUFFER;
		memcpy(&ql, misc->data, sizeof(ql));
		enc->quality_level = ql.quality_level;
		enc->prioritize_speed = ql.quality_level >= 2;
		break;
	}
	default:
		/* Accept optional misc parameters (e.g. HRD, MaxFrameSize,
		 * Quantization, SkipFrame) that stateful firmware handles
		 * internally so clients like FFmpeg/Chromium do not abort. */
		break;
	}

	return VA_STATUS_SUCCESS;
}

static VAStatus enc_parse_h264_seq(struct v4l2r_context *ctx,
				   const struct v4l2r_buffer *buf)
{
	struct v4l2r_enc *enc = ctx->enc;
	const VAEncSequenceParameterBufferH264 *seq;

	if (v4l2r_buffer_bytes(buf) < sizeof(*seq))
		return VA_STATUS_ERROR_INVALID_BUFFER;
	seq = buf->data;

	if (!enc->streaming) {
		if (seq->picture_width_in_mbs && seq->picture_height_in_mbs) {
			uint64_t coded_w = (uint64_t)seq->picture_width_in_mbs * 16u;
			uint64_t coded_h = (uint64_t)seq->picture_height_in_mbs * 16u;

			if (seq->frame_cropping_flag) {
				uint64_t unit_x = 2u;
				uint64_t unit_y = 2u * (2u - (seq->seq_fields.bits.frame_mbs_only_flag ? 1u : 0u));
				uint64_t crop_x = unit_x *
					((uint64_t)seq->frame_crop_left_offset +
					 seq->frame_crop_right_offset);
				uint64_t crop_y = unit_y *
					((uint64_t)seq->frame_crop_top_offset +
					 seq->frame_crop_bottom_offset);

				if (crop_x >= coded_w || crop_y >= coded_h)
					return VA_STATUS_ERROR_INVALID_BUFFER;
				coded_w -= crop_x;
				coded_h -= crop_y;
				if (!coded_w || !coded_h ||
				    coded_w > UINT32_MAX || coded_h > UINT32_MAX)
					return VA_STATUS_ERROR_INVALID_BUFFER;
				enc->seq_width = (uint32_t)coded_w;
				enc->seq_height = (uint32_t)coded_h;
				enc->have_seq_crop = true;
			} else if (coded_w <= UINT32_MAX && coded_h <= UINT32_MAX) {
				enc->seq_width = (uint32_t)coded_w;
				enc->seq_height = (uint32_t)coded_h;
				enc->have_seq_crop = false;
			}
		} else if (seq->frame_cropping_flag) {
			return VA_STATUS_ERROR_INVALID_BUFFER;
		}
	}

	if (seq->level_idc)
		enc->level_idc = seq->level_idc;
	if (!enc->streaming) {
		if (seq->intra_period == 1)
			enc->gop_size = 1;
		else if (seq->intra_idr_period)
			enc->gop_size = clamp_u32(seq->intra_idr_period, 1, 65535);
		else if (seq->intra_period)
			enc->gop_size = clamp_u32(seq->intra_period, 1, 65535);
		else
			enc->gop_size = V4L2R_ENC_GOP_OPEN;
	}

	/* In VBR mode clients write peak bitrate into seq->bits_per_second
	 * while MiscParameterTypeRateControl carries target_percentage; never
	 * overwrite an already-applied RC bitrate on subsequent IDRs. */
	if (seq->bits_per_second && !enc->have_rc_bitrate)
		enc->bitrate = clamp_u32(seq->bits_per_second,
					 V4L2R_ENC_MIN_BITRATE,
					 enc_max_bitrate(ctx));

	if (seq->vui_parameters_present_flag &&
	    seq->vui_fields.bits.timing_info_present_flag &&
	    seq->num_units_in_tick && seq->time_scale) {
		/* H.264 VUI timing: fps = time_scale / (2 * num_units_in_tick). */
		uint64_t den = (uint64_t)seq->num_units_in_tick * 2;
		uint64_t num = seq->time_scale;

		while (den > UINT32_MAX || num > UINT32_MAX) {
			den >>= 1;
			num >>= 1;
		}
		if (num && den) {
			enc->fps_num = (uint32_t)num;
			enc->fps_den = (uint32_t)den;
		}
	}

	return VA_STATUS_SUCCESS;
}

static VAStatus enc_parse_hevc_seq(struct v4l2r_context *ctx,
				   const struct v4l2r_buffer *buf)
{
	struct v4l2r_enc *enc = ctx->enc;
	const VAEncSequenceParameterBufferHEVC *seq;

	if (v4l2r_buffer_bytes(buf) < sizeof(*seq))
		return VA_STATUS_ERROR_INVALID_BUFFER;
	seq = buf->data;

	if (!enc->streaming &&
	    seq->pic_width_in_luma_samples && seq->pic_height_in_luma_samples) {
		enc->seq_width = seq->pic_width_in_luma_samples;
		enc->seq_height = seq->pic_height_in_luma_samples;
		enc->have_seq_crop = false;
	}

	if (seq->general_level_idc)
		enc->level_idc = seq->general_level_idc;
	if (!enc->streaming) {
		if (seq->intra_idr_period)
			enc->gop_size = clamp_u32(seq->intra_idr_period, 1, 65535);
		else if (seq->intra_period)
			enc->gop_size = clamp_u32(seq->intra_period, 1, 65535);
		else
			enc->gop_size = V4L2R_ENC_GOP_OPEN;
	}

	if (seq->bits_per_second && !enc->have_rc_bitrate)
		enc->bitrate = clamp_u32(seq->bits_per_second,
					 V4L2R_ENC_MIN_BITRATE,
					 enc_max_bitrate(ctx));

	if (seq->vui_parameters_present_flag &&
	    seq->vui_fields.bits.vui_timing_info_present_flag &&
	    seq->vui_num_units_in_tick && seq->vui_time_scale) {
		enc->fps_num = seq->vui_time_scale;
		enc->fps_den = seq->vui_num_units_in_tick;
	}

	return VA_STATUS_SUCCESS;
}

static VAStatus enc_resolve_coded_buf(struct v4l2r_context *ctx,
				      VABufferID coded_id)
{
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2r_buffer *coded;
	bool ok;

	pthread_mutex_lock(&drv->mutex);
	coded = V4L2R_BUFFER(drv, coded_id);
	ok = coded && coded->type == VAEncCodedBufferType &&
	     coded->context_id == ctx->id;
	pthread_mutex_unlock(&drv->mutex);

	if (!ok) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_DEBUG, V4L2R_DIAG_CLIENT,
			   "enc-render", 0,
			   "invalid or foreign coded buffer 0x%08x", coded_id);
		return VA_STATUS_ERROR_INVALID_BUFFER;
	}
	ctx->enc->coded_buf_id = coded_id;
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_enc_render_buffer(struct v4l2r_context *ctx,
				 struct v4l2r_buffer *buf)
{
	struct v4l2r_enc *enc = ctx->enc;
	bool hevc = profile_is_hevc(ctx->profile);

	switch (buf->type) {
	case VAEncSequenceParameterBufferType:
		return hevc ? enc_parse_hevc_seq(ctx, buf) :
			      enc_parse_h264_seq(ctx, buf);

	case VAEncPictureParameterBufferType:
		if (hevc) {
			const VAEncPictureParameterBufferHEVC *pic;
			VAStatus st;

			if (v4l2r_buffer_bytes(buf) < sizeof(*pic))
				return VA_STATUS_ERROR_INVALID_BUFFER;
			pic = buf->data;
			st = enc_resolve_coded_buf(ctx, pic->coded_buf);
			if (st != VA_STATUS_SUCCESS)
				return st;
			if (pic->pic_fields.bits.idr_pic_flag)
				enc->idr_requested = true;
			if (pic->pic_fields.bits.idr_pic_flag ||
			    pic->pic_fields.bits.coding_type == 1 ||
			    (pic->nal_unit_type >= 16 && pic->nal_unit_type <= 21))
				enc->force_keyframe = true;
			enc->pic_init_qp = pic->pic_init_qp;
			enc->last_picture = pic->last_picture;
			enc->have_pic_param = true;
			return VA_STATUS_SUCCESS;
		} else {
			const VAEncPictureParameterBufferH264 *pic;
			VAStatus st;

			if (v4l2r_buffer_bytes(buf) < sizeof(*pic))
				return VA_STATUS_ERROR_INVALID_BUFFER;
			pic = buf->data;
			st = enc_resolve_coded_buf(ctx, pic->coded_buf);
			if (st != VA_STATUS_SUCCESS)
				return st;
			if (pic->pic_fields.bits.idr_pic_flag) {
				enc->force_keyframe = true;
				enc->idr_requested = true;
			}
			enc->pic_init_qp = pic->pic_init_qp;
			enc->last_picture = pic->last_picture;
			enc->have_pic_param = true;
			return VA_STATUS_SUCCESS;
		}

	case VAEncSliceParameterBufferType:
		if (hevc) {
			const VAEncSliceParameterBufferHEVC *sl;

			if (v4l2r_buffer_bytes(buf) < sizeof(*sl))
				return VA_STATUS_ERROR_INVALID_BUFFER;
			sl = buf->data;
			if (sl->slice_type == 2) /* HEVC I slice */
				enc->force_keyframe = true;
			if (!enc->have_slice_qp_delta) {
				enc->slice_qp_delta = sl->slice_qp_delta;
				enc->have_slice_qp_delta = true;
			}
			return VA_STATUS_SUCCESS;
		} else {
			const VAEncSliceParameterBufferH264 *sl;

			if (v4l2r_buffer_bytes(buf) < sizeof(*sl))
				return VA_STATUS_ERROR_INVALID_BUFFER;
			sl = buf->data;
			if (sl->slice_type == 2 || sl->slice_type == 7)
				enc->force_keyframe = true;
			if (!enc->have_slice_qp_delta) {
				enc->slice_qp_delta = sl->slice_qp_delta;
				enc->have_slice_qp_delta = true;
			}
			return VA_STATUS_SUCCESS;
		}

	case VAEncMiscParameterBufferType:
		return enc_parse_misc_param(ctx, buf);

	case VAEncPackedHeaderParameterBufferType:
	case VAEncPackedHeaderDataBufferType:
	case VAQMatrixBufferType:
	case VAIQMatrixBufferType:
		/* Tolerated cleanly: firmware generates parameter sets, slice
		 * headers and scaling matrices natively. */
		return VA_STATUS_SUCCESS;

	default:
		return VA_STATUS_ERROR_UNSUPPORTED_BUFFERTYPE;
	}
}

/* --- V4L2 M2M session setup & frame execution --- */

static bool view_plane_layout(const struct v4l2r_frame_view *view,
			      unsigned int plane, unsigned int *obj_idx,
			      uint32_t *offset, uint32_t *pitch)
{
	if (view->has_layout) {
		*obj_idx = view->plane_obj[plane];
		*offset = view->plane_offset[plane];
		*pitch = view->plane_pitch[plane] ?
			 view->plane_pitch[plane] : view->pitch;
		return true;
	}
	if (plane == 0) {
		*obj_idx = 0;
		*offset = 0;
		*pitch = view->pitch;
		return true;
	}
	*obj_idx = view->nb_planes > 1 ? 1 : 0;
	if (view->nb_planes > 1) {
		*offset = 0;
	} else {
		uint64_t uv_off = (uint64_t)view->pitch * view->height;

		if (uv_off > UINT32_MAX)
			return false;
		*offset = (uint32_t)uv_off;
	}
	*pitch = view->pitch;
	return true;
}

/*
 * Derive visible encode dimensions before starting the V4L2 session:
 *  - H.264 explicit frame crop from VAEncSequenceParameterBufferH264 takes
 *    precedence (e.g. 1920x1088 MB-aligned context cropped to 1920x1080).
 *  - Otherwise (including HEVC, whose VA-API sequence buffer has no
 *    conformance window fields), trim small (< 64 px) macroblock/CTU
 *    alignment padding back to the source surface's logical dimensions
 *    (e.g. 3456x2240 -> 3456x2234) while still rejecting genuinely
 *    undersized surfaces.
 */
static VAStatus enc_resolve_visible_dims(struct v4l2r_context *ctx,
					 const struct v4l2r_surface *src)
{
	struct v4l2r_enc *enc = ctx->enc;
	const struct v4l2r_encoder *e = &ctx->drv->encoders[enc->encoder_index];
	uint32_t w, h;

	if (enc->have_seq_crop) {
		w = enc->seq_width;
		h = enc->seq_height;
	} else {
		w = enc->seq_width ? enc->seq_width : ctx->picture_width;
		h = enc->seq_height ? enc->seq_height : ctx->picture_height;
		if (src->width < w && w - src->width < 64u && !(src->width & 1u))
			w = src->width;
		if (src->height < h && h - src->height < 64u && !(src->height & 1u))
			h = src->height;
	}

	if (!encoder_supports_dims(e, ctx->profile, w, h)) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_UNSUPPORTED,
			   "enc-dims", -EINVAL,
			   "visible encode size %ux%u is unsupported for %s",
			   w, h, vaProfileStr(ctx->profile));
		return VA_STATUS_ERROR_RESOLUTION_NOT_SUPPORTED;
	}

	enc->width = w;
	enc->height = h;
	return VA_STATUS_SUCCESS;
}

/*
 * Apple AVE DMABUF zero-copy requirements (ave-v4l2.c / ave-sess.c / ave-writer.c):
 *  - Single contiguous DMA-BUF carrying Y followed immediately by UV at
 *    y_offset + stride * height (exact visible height, NOT aligned height).
 *  - Linear modifier, 64-byte aligned y_offset and stride (y_offset == 0 when
 *    single-planar, since struct v4l2_buffer has no data_offset).
 *  - Backing size >= y_offset + stride * ALIGN(height, 16) * 3 / 2.
 */
static bool enc_view_dmabuf_ok(const struct v4l2r_enc *enc,
			       const struct v4l2r_frame_view *view,
			       uint32_t *out_y_off, uint32_t *out_stride)
{
	unsigned int obj0, obj1;
	uint32_t off0, off1, pitch0, pitch1;
	uint32_t sample_bytes = enc->raw_fourcc == V4L2_PIX_FMT_NV12 ? 1 : 2;
	uint32_t min_stride = enc->width * sample_bytes;
	uint32_t aligned_h = (enc->height + 15u) & ~15u;
	uint64_t need_bytes;

	if (view->pixelformat != enc->raw_fourcc || view->nb_planes != 1 ||
	    view->dmabuf_fd[0] < 0)
		return false;

	if (!v4l2r_modifier_is_linear(view->drm_modifier))
		return false;

	if (!view_plane_layout(view, 0, &obj0, &off0, &pitch0) ||
	    !view_plane_layout(view, 1, &obj1, &off1, &pitch1))
		return false;

	if (obj0 != 0 || obj1 != 0)
		return false;
	if (!enc->mplane && off0 != 0)
		return false;
	if ((off0 & 63u) || (pitch0 & 63u) || pitch0 != pitch1)
		return false;
	if (pitch0 < min_stride || pitch0 > 2u * 4096u * sample_bytes)
		return false;
	if ((uint64_t)off1 != (uint64_t)off0 + (uint64_t)pitch0 * enc->height)
		return false;

	need_bytes = (uint64_t)pitch0 * aligned_h * 3 / 2;
	if ((uint64_t)off0 + need_bytes > view->plane_size[0])
		return false;

	if (out_y_off)
		*out_y_off = off0;
	if (out_stride)
		*out_stride = pitch0;
	return true;
}

struct enc_dmabuf_mplane_layout {
	unsigned int obj[2];
	uint32_t off[2];
	uint32_t stride[2];
};

static bool enc_mplane_spans_ok(const struct enc_dmabuf_mplane_layout *mp,
				const struct v4l2r_frame_view *view,
				uint64_t size0, uint64_t size1)
{
	uint64_t end0 = (uint64_t)mp->off[0] + size0;
	uint64_t end1 = (uint64_t)mp->off[1] + size1;

	if (end0 > UINT32_MAX || end1 > UINT32_MAX)
		return false;
	if (end0 > view->plane_size[mp->obj[0]] ||
	    end1 > view->plane_size[mp->obj[1]])
		return false;
	if ((mp->obj[0] == mp->obj[1] ||
	     view->dmabuf_fd[mp->obj[0]] == view->dmabuf_fd[mp->obj[1]]) &&
	    !(end0 <= mp->off[1] || end1 <= mp->off[0]))
		return false;
	return true;
}

/*
 * Check whether a surface can be submitted via 2-plane V4L2_PIX_FMT_NV12M /
 * V4L2_PIX_FMT_P010M zero-copy DMABUF (separate Y/UV DMA-BUFs or non-contiguous
 * UV offset such as 1088-padded 1080p).
 */
static bool enc_view_dmabuf_mplane_ok(const struct v4l2r_enc *enc,
				      const struct v4l2r_frame_view *view,
				      struct enc_dmabuf_mplane_layout *out)
{
	struct enc_dmabuf_mplane_layout mp;
	uint32_t sample_bytes = enc->raw_fourcc == V4L2_PIX_FMT_NV12 ? 1 : 2;
	uint32_t min_stride_y = enc->width * sample_bytes;
	uint32_t min_stride_uv = ((enc->width + 1u) & ~1u) * sample_bytes;
	uint32_t max_stride = 2u * 4096u * sample_bytes;
	uint64_t need_y, need_uv;

	if (!enc->mplane || !raw_fourcc_mplane(enc->raw_fourcc))
		return false;
	if (view->pixelformat != enc->raw_fourcc)
		return false;
	if (!v4l2r_modifier_is_linear(view->drm_modifier))
		return false;
	if (!view_plane_layout(view, 0, &mp.obj[0], &mp.off[0], &mp.stride[0]) ||
	    !view_plane_layout(view, 1, &mp.obj[1], &mp.off[1], &mp.stride[1]))
		return false;
	if (mp.obj[0] >= view->nb_planes || mp.obj[1] >= view->nb_planes)
		return false;
	if (view->dmabuf_fd[mp.obj[0]] < 0 || view->dmabuf_fd[mp.obj[1]] < 0)
		return false;
	if ((mp.off[0] & 63u) || (mp.off[1] & 63u) ||
	    (mp.stride[0] & 63u) || (mp.stride[1] & 63u))
		return false;
	if (mp.stride[0] < min_stride_y || mp.stride[0] > max_stride ||
	    mp.stride[1] < min_stride_uv || mp.stride[1] > max_stride)
		return false;

	need_y = (uint64_t)mp.stride[0] * enc->height;
	need_uv = (uint64_t)mp.stride[1] * ((enc->height + 1u) / 2u);
	if (!enc_mplane_spans_ok(&mp, view, need_y, need_uv))
		return false;

	if (out)
		*out = mp;
	return true;
}

static int32_t enc_effective_cqp_qp(const struct v4l2r_enc *enc)
{
	if (enc->cqp_qp >= 0)
		return enc->cqp_qp;
	if (enc->pic_init_qp < 0)
		return 26;

	/* In CQP mode FFmpeg leaves rc.initial_qp = 0, puts the requested
	 * P-frame QP in pic_init_qp, and applies a negative slice_qp_delta on
	 * frame 0's IDR via i_quant_factor = 0.8. Ignore that negative IDR
	 * bias when latching the session-wide CONSTANT_QUALITY control. */
	if (enc->force_keyframe && enc->have_slice_qp_delta &&
	    enc->slice_qp_delta < 0)
		return enc->pic_init_qp < 0 ? 0 :
		       (enc->pic_init_qp > 51 ? 51 : enc->pic_init_qp);

	int32_t q = enc->pic_init_qp +
		    (enc->have_slice_qp_delta ? enc->slice_qp_delta : 0);

	return q < 0 ? 0 : (q > 51 ? 51 : q);
}

static int enc_apply_session_controls(struct v4l2r_context *ctx)
{
	struct v4l2r_enc *enc = ctx->enc;
	bool hevc = profile_is_hevc(ctx->profile);
	uint32_t max_br = enc_max_bitrate(ctx);
	uint32_t max_peak = max_br * 2u;
	int fd = enc->fd;
	int ret;

	/* Low-delay mode (0 B-frames): mandatory for 1-to-1 VA-API frame
	 * output correspondence without B-frame pyramid buffering. Verify the
	 * encoder actually runs with 0 B-frames if S_CTRL fails. */
	ret = enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_B_FRAMES, 0);
	if (ret < 0) {
		if (ret != -ENOTTY && ret != -EINVAL)
			return ret;
		struct v4l2_control cur = { .id = V4L2_CID_MPEG_VIDEO_B_FRAMES };

		if (ioctl(fd, VIDIOC_G_CTRL, &cur) == 0 && cur.value != 0)
			return ret;
	}
	(void)enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			   V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	enc->applied_gop_size = 0;
	enc->gop_phase_shifted = false;
	if (enc->gop_size == V4L2R_ENC_GOP_OPEN) {
		struct v4l2_query_ext_ctrl gop = {
			.id = V4L2_CID_MPEG_VIDEO_GOP_SIZE,
		};

		/* Without a range to read, the encoder keeps its own GOP. */
		if (ioctl(fd, VIDIOC_QUERY_EXT_CTRL, &gop) == 0 && gop.maximum > 0)
			(void)enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_GOP_SIZE,
					   (int32_t)(gop.maximum > INT32_MAX ?
						     INT32_MAX : gop.maximum));
	} else {
		struct v4l2_control ctrl = {
			.id = V4L2_CID_MPEG_VIDEO_GOP_SIZE,
			.value = (int32_t)clamp_u32(enc->gop_size, 0, 65535),
		};

		if (ioctl(fd, VIDIOC_S_CTRL, &ctrl) == 0 && ctrl.value > 0)
			enc->applied_gop_size = (uint32_t)ctrl.value;
	}

	if (hevc) {
#ifdef V4L2_CID_MPEG_VIDEO_HEVC_PROFILE
		int32_t prof = ctx->profile == VAProfileHEVCMain10 ?
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10 :
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN;
		ret = enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE, prof);
		if (ret < 0 && ret != -ENOTTY)
			return ret;
#endif
#ifdef V4L2_CID_MPEG_VIDEO_HEVC_LEVEL
		if (enc->level_idc)
			(void)enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
					   map_hevc_level((uint8_t)enc->level_idc));
#endif
#ifdef V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP
		if (enc->min_qp)
			(void)enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP,
					   (int32_t)enc->min_qp);
		if (enc->max_qp)
			(void)enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP,
					   (int32_t)enc->max_qp);
#endif
	} else {
		int32_t prof = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN;

		if (ctx->profile == VAProfileH264ConstrainedBaseline)
			prof = V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE;
		else if (ctx->profile == VAProfileH264High)
			prof = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH;
		ret = enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_PROFILE, prof);
		if (ret < 0 && ret != -ENOTTY)
			return ret;
		if (enc->level_idc)
			(void)enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
					   map_h264_level((uint8_t)enc->level_idc));
		if (enc->min_qp)
			(void)enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_MIN_QP,
					   (int32_t)enc->min_qp);
		if (enc->max_qp)
			(void)enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
					   (int32_t)enc->max_qp);
	}

	if (enc->rc_mode == VA_RC_CQP || enc->rc_mode == VA_RC_ICQ) {
#ifdef V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY
		int32_t qp = enc_effective_cqp_qp(enc);

		ret = enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
				   V4L2_MPEG_VIDEO_BITRATE_MODE_CQ);
		if (ret < 0 && ret != -ENOTTY)
			return ret;
		(void)enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY,
				   qp_to_ave_quality(qp));
#endif
	} else {
		uint32_t br = clamp_u32(enc->bitrate, V4L2R_ENC_MIN_BITRATE, max_br);
		bool cbr = enc->rc_mode == VA_RC_CBR;
		int32_t mode = cbr ? V4L2_MPEG_VIDEO_BITRATE_MODE_CBR :
				     V4L2_MPEG_VIDEO_BITRATE_MODE_VBR;

		ret = enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE_MODE, mode);
		if (ret < 0 && ret != -ENOTTY)
			return ret;
		ret = enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE, (int32_t)br);
		if (ret == 0) {
			enc->last_applied_bitrate = br;
		} else if (ret == -ENOTTY || ret == -EOPNOTSUPP) {
			enc->bitrate_unsupported = true;
		} else if (ret != -EINVAL) {
			return ret;
		}
		if (!cbr && enc->bitrate_peak)
			(void)enc_set_ctrl(fd, V4L2_CID_MPEG_VIDEO_BITRATE_PEAK,
					   (int32_t)clamp_u32(enc->bitrate_peak,
							      br, max_peak));
	}

	if (enc->prioritize_speed &&
	    ctx->drv->encoders[enc->encoder_index].has_prioritize_speed)
		(void)enc_set_ctrl(fd, V4L2_CID_APPLE_AVE_PRIORITIZE_SPEED, 1);

	return 0;
}

static int enc_setup_queue_mmap(int fd, enum v4l2_buf_type type,
				unsigned int req_count,
				struct v4l2r_enc_buf *bufs,
				unsigned int *nb_bufs)
{
	struct v4l2_requestbuffers req = {
		.count = req_count,
		.type = type,
		.memory = V4L2_MEMORY_MMAP,
	};

	if (ioctl(fd, VIDIOC_REQBUFS, &req) < 0)
		return -errno;
	if (!req.count)
		return -ENOMEM;

	unsigned int count = req.count > V4L2R_ENC_MAX_BUFS ?
			     V4L2R_ENC_MAX_BUFS : req.count;

	for (unsigned int i = 0; i < count; i++) {
		struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
		struct v4l2_buffer buf = {
			.type = type,
			.memory = V4L2_MEMORY_MMAP,
			.index = i,
		};
		uint32_t length, offset;
		void *addr;

		if (V4L2_TYPE_IS_MULTIPLANAR(type)) {
			buf.length = 1;
			buf.m.planes = planes;
		}
		if (ioctl(fd, VIDIOC_QUERYBUF, &buf) < 0)
			return -errno;

		if (V4L2_TYPE_IS_MULTIPLANAR(type)) {
			length = buf.m.planes[0].length;
			offset = buf.m.planes[0].m.mem_offset;
		} else {
			length = buf.length;
			offset = buf.m.offset;
		}

		addr = mmap(NULL, length, PROT_READ | PROT_WRITE, MAP_SHARED,
			    fd, offset);
		if (addr == MAP_FAILED)
			return -errno;

		bufs[i].addr = addr;
		bufs[i].size = length;
		bufs[i].offset = offset;
		*nb_bufs = i + 1;
	}

	return 0;
}

static int enc_configure_and_start_one(struct v4l2r_context *ctx,
				       const struct v4l2r_frame_view *src_view)
{
	struct v4l2r_enc *enc = ctx->enc;
	enum v4l2_buf_type cap_type = enc->mplane ?
		V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
		V4L2_BUF_TYPE_VIDEO_CAPTURE;
	enum v4l2_buf_type out_type = enc->mplane ?
		V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE :
		V4L2_BUF_TYPE_VIDEO_OUTPUT;
	struct v4l2_streamparm parm = { .type = out_type };
	struct enc_dmabuf_mplane_layout mp_layout = {0};
	uint32_t dmabuf_y_off = 0, dmabuf_stride = 0;
	bool use_dmabuf = enc_view_dmabuf_ok(enc, src_view,
					     &dmabuf_y_off, &dmabuf_stride);
	bool use_two_plane = false;
	int ret;

	/* 1. Coded CAPTURE format first (Apple AVE derives raw limits from it). */
	memset(&enc->capture_format, 0, sizeof(enc->capture_format));
	enc->capture_format.type = cap_type;
	if (enc->mplane) {
		enc->capture_format.fmt.pix_mp.pixelformat = enc->coded_fourcc;
		enc->capture_format.fmt.pix_mp.width = enc->width;
		enc->capture_format.fmt.pix_mp.height = enc->height;
		enc->capture_format.fmt.pix_mp.num_planes = 1;
	} else {
		enc->capture_format.fmt.pix.pixelformat = enc->coded_fourcc;
		enc->capture_format.fmt.pix.width = enc->width;
		enc->capture_format.fmt.pix.height = enc->height;
	}
	if (ioctl(enc->fd, VIDIOC_S_FMT, &enc->capture_format) < 0)
		return -errno;
	if (v4l2r_format_pixelformat(&enc->capture_format) != enc->coded_fourcc)
		return -EINVAL;

	/* 2. Raw OUTPUT format second.
	 *    If the input surface is non-contiguous or 2-plane (e.g. 1088-padded
	 *    1080p UV offset or separate Y/UV DMA-BUFs), probe 2-plane NV12M / P010M
	 *    for zero-copy DMABUF before falling back to single-plane MMAP copy. */
	if (!use_dmabuf && enc_view_dmabuf_mplane_ok(enc, src_view, &mp_layout)) {
		uint32_t mp_fourcc = raw_fourcc_mplane(enc->raw_fourcc);

		if (mp_fourcc && enum_has_format(enc->fd, out_type, mp_fourcc)) {
			struct v4l2_format mp_fmt = { .type = out_type };

			mp_fmt.fmt.pix_mp.pixelformat = mp_fourcc;
			mp_fmt.fmt.pix_mp.width = enc->width;
			mp_fmt.fmt.pix_mp.height = enc->height;
			mp_fmt.fmt.pix_mp.num_planes = 2;
			mp_fmt.fmt.pix_mp.plane_fmt[0].bytesperline = mp_layout.stride[0];
			mp_fmt.fmt.pix_mp.plane_fmt[1].bytesperline = mp_layout.stride[1];

			if (ioctl(enc->fd, VIDIOC_S_FMT, &mp_fmt) == 0 &&
			    v4l2r_format_pixelformat(&mp_fmt) == mp_fourcc &&
			    v4l2r_format_width(&mp_fmt) == enc->width &&
			    v4l2r_format_height(&mp_fmt) == enc->height &&
			    mp_fmt.fmt.pix_mp.num_planes == 2 &&
			    mp_fmt.fmt.pix_mp.plane_fmt[0].bytesperline == mp_layout.stride[0] &&
			    mp_fmt.fmt.pix_mp.plane_fmt[1].bytesperline == mp_layout.stride[1] &&
			    enc_mplane_spans_ok(&mp_layout, src_view,
						mp_fmt.fmt.pix_mp.plane_fmt[0].sizeimage,
						mp_fmt.fmt.pix_mp.plane_fmt[1].sizeimage)) {
				enc->output_format = mp_fmt;
				use_dmabuf = true;
				use_two_plane = true;
			}
		}
	}

	if (!use_two_plane) {
		memset(&enc->output_format, 0, sizeof(enc->output_format));
		enc->output_format.type = out_type;
		if (enc->mplane) {
			enc->output_format.fmt.pix_mp.pixelformat = enc->raw_fourcc;
			enc->output_format.fmt.pix_mp.width = enc->width;
			enc->output_format.fmt.pix_mp.height = enc->height;
			enc->output_format.fmt.pix_mp.num_planes = 1;
			if (use_dmabuf)
				enc->output_format.fmt.pix_mp.plane_fmt[0].bytesperline =
					dmabuf_stride;
		} else {
			enc->output_format.fmt.pix.pixelformat = enc->raw_fourcc;
			enc->output_format.fmt.pix.width = enc->width;
			enc->output_format.fmt.pix.height = enc->height;
			if (use_dmabuf)
				enc->output_format.fmt.pix.bytesperline = dmabuf_stride;
		}
		if (ioctl(enc->fd, VIDIOC_S_FMT, &enc->output_format) < 0)
			return -errno;
		if (v4l2r_format_pixelformat(&enc->output_format) != enc->raw_fourcc ||
		    v4l2r_format_width(&enc->output_format) != enc->width ||
		    v4l2r_format_height(&enc->output_format) != enc->height)
			return -EINVAL;

		/* Verify the kernel kept the imported stride and size for DMABUF;
		 * otherwise fall back cleanly to MMAP copy before allocating queues. */
		if (use_dmabuf) {
			uint32_t negotiated_stride =
				v4l2r_format_bytesperline(&enc->output_format);
			uint32_t negotiated_size = enc->mplane ?
				enc->output_format.fmt.pix_mp.plane_fmt[0].sizeimage :
				enc->output_format.fmt.pix.sizeimage;

			if (negotiated_stride != dmabuf_stride ||
			    (uint64_t)dmabuf_y_off + negotiated_size >
			    src_view->plane_size[0])
				use_dmabuf = false;
		}
	}

	/* Refresh CAPTURE format (S_FMT(OUTPUT) updates CAPTURE sizeimage). */
	if (ioctl(enc->fd, VIDIOC_G_FMT, &enc->capture_format) < 0)
		return -errno;

	/* 3. Framerate (best-effort; ignore ENOTTY). */
	parm.parm.output.timeperframe.numerator = enc->fps_den ? enc->fps_den : 1;
	parm.parm.output.timeperframe.denominator = enc->fps_num ? enc->fps_num : 30;
	(void)ioctl(enc->fd, VIDIOC_S_PARM, &parm);

	/* 4. Session codec/RC controls. */
	ret = enc_apply_session_controls(ctx);
	if (ret < 0)
		return ret;

	/* 5. Allocate OUTPUT & CAPTURE queues. */
	enc->output_memory = use_dmabuf ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
	enc->output_two_plane = use_two_plane;
	if (use_dmabuf) {
		struct v4l2_requestbuffers req = {
			.count = 2,
			.type = out_type,
			.memory = V4L2_MEMORY_DMABUF,
		};

		if (ioctl(enc->fd, VIDIOC_REQBUFS, &req) < 0)
			return -errno;
		if (!req.count)
			return -ENOMEM;
		enc->nb_out_bufs = req.count > V4L2R_ENC_MAX_BUFS ?
				   V4L2R_ENC_MAX_BUFS : req.count;
	} else {
		ret = enc_setup_queue_mmap(enc->fd, out_type, 2,
					   enc->out_bufs, &enc->nb_out_bufs);
		if (ret < 0)
			return ret;
	}

	ret = enc_setup_queue_mmap(enc->fd, cap_type, 2,
				   enc->cap_bufs, &enc->nb_cap_bufs);
	if (ret < 0)
		return ret;

	/* 6. STREAMON both queues. */
	if (ioctl(enc->fd, VIDIOC_STREAMON, &out_type) < 0)
		return -errno;
	if (ioctl(enc->fd, VIDIOC_STREAMON, &cap_type) < 0) {
		int err = -errno;

		ioctl(enc->fd, VIDIOC_STREAMOFF, &out_type);
		return err;
	}

	enc->streaming = true;
	{
		uint32_t active_raw_fourcc = v4l2r_format_pixelformat(&enc->output_format);

		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_INFO, V4L2R_DIAG_INFO, "enc-start", 0,
			   "started %.4s -> %.4s %ux%u (%s, %u out / %u cap bufs) on %s",
			   (const char *)&active_raw_fourcc,
			   (const char *)&enc->coded_fourcc,
			   enc->width, enc->height,
			   use_dmabuf ? (use_two_plane ? "dmabuf 2-plane zero-copy" :
							 "dmabuf zero-copy") : "mmap",
			   enc->nb_out_bufs, enc->nb_cap_bufs,
			   ctx->drv->encoders[enc->encoder_index].video_path);
	}
	return 0;
}

static int enc_start_session(struct v4l2r_context *ctx,
			     const struct v4l2r_frame_view *src_view)
{
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2r_enc *enc = ctx->enc;
	int ret = enc_configure_and_start_one(ctx, src_view);

	if (ret == 0 || ret != -EBUSY)
		return ret;

	/* The node is full (e.g. AVE_MAX_SESSIONS reached by other
	 * processes): fail over to the next least-loaded capable node. */
	uint32_t skip = 1u << enc->encoder_index;
	int i;

	while ((i = enc_pick_instance(drv, ctx->profile, enc->width,
				      enc->height, skip)) >= 0) {
		skip |= 1u << i;
		enc_stop_and_close(drv, enc);
		if (enc_open_instance(drv, enc, (unsigned int)i) < 0)
			continue;

		ret = enc_configure_and_start_one(ctx, src_view);
		if (ret == 0)
			return 0;
		if (ret != -EBUSY)
			return ret;
	}

	return -EBUSY;
}

static int enc_dequeue_until(int fd, struct v4l2_buffer *buf, short event,
			     uint64_t deadline)
{
	for (;;) {
		if (ioctl(fd, VIDIOC_DQBUF, buf) == 0)
			return 0;
		int err = -errno;

		if (err == -EINTR) {
			if (v4l2r_now_ns() >= deadline)
				return -ETIMEDOUT;
			continue;
		}
		if (err != -EAGAIN)
			return err;
		err = v4l2r_poll_until(fd, event, deadline);
		if (err < 0)
			return err;
	}
}

static VAStatus enc_copy_view_to_mmap(const struct v4l2r_enc *enc,
				      const struct v4l2r_frame_view *view,
				      struct v4l2r_enc_buf *dst,
				      uint32_t *bytesused_out)
{
	uint32_t sample_bytes = enc->raw_fourcc == V4L2_PIX_FMT_NV12 ? 1 : 2;
	uint32_t dst_stride = v4l2r_format_bytesperline(&enc->output_format);
	uint32_t dst_sizeimage = enc->mplane ?
		enc->output_format.fmt.pix_mp.plane_fmt[0].sizeimage :
		enc->output_format.fmt.pix.sizeimage;
	uint32_t y_rows = enc->height;
	uint32_t uv_rows = (enc->height + 1u) / 2;
	size_t y_row_bytes = (size_t)enc->width * sample_bytes;
	size_t uv_row_bytes = ((size_t)enc->width + 1u) / 2 * 2 * sample_bytes;
	unsigned int obj0, obj1;
	uint32_t off0, off1, pitch0, pitch1;
	uint8_t *dst_y = dst->addr;
	uint8_t *dst_uv;

	if (!v4l2r_modifier_is_linear(view->drm_modifier))
		return VA_STATUS_ERROR_INVALID_SURFACE;

	if (!dst_y || !dst_stride || dst_stride < y_row_bytes ||
	    dst_stride < uv_row_bytes || dst_sizeimage > dst->size)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	if ((uint64_t)dst_stride * (y_rows + uv_rows) > dst->size)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	if (!view_plane_layout(view, 0, &obj0, &off0, &pitch0) ||
	    !view_plane_layout(view, 1, &obj1, &off1, &pitch1))
		return VA_STATUS_ERROR_OPERATION_FAILED;

	if (obj0 >= view->nb_planes || obj1 >= view->nb_planes ||
	    !view->map[obj0] || !view->map[obj1])
		return VA_STATUS_ERROR_OPERATION_FAILED;

	if (y_row_bytes > pitch0 || uv_row_bytes > pitch1 ||
	    (uint64_t)off0 + (uint64_t)(y_rows - 1) * pitch0 + y_row_bytes >
	    view->plane_size[obj0] ||
	    (uint64_t)off1 + (uint64_t)(uv_rows - 1) * pitch1 + uv_row_bytes >
	    view->plane_size[obj1])
		return VA_STATUS_ERROR_OPERATION_FAILED;

	const uint8_t *src_y = (const uint8_t *)view->map[obj0] + off0;
	const uint8_t *src_uv = (const uint8_t *)view->map[obj1] + off1;

	/* Apple AVE reads UV directly after visible height luma lines
	 * (ave-writer.c: y + p->stride * p->height). */
	dst_uv = dst_y + (size_t)dst_stride * y_rows;

	if (pitch0 == dst_stride && y_row_bytes == dst_stride) {
		memcpy(dst_y, src_y, (size_t)dst_stride * y_rows);
	} else {
		for (uint32_t y = 0; y < y_rows; y++)
			memcpy(dst_y + (size_t)y * dst_stride,
			       src_y + (size_t)y * pitch0, y_row_bytes);
	}

	if (pitch1 == dst_stride && uv_row_bytes == dst_stride) {
		memcpy(dst_uv, src_uv, (size_t)dst_stride * uv_rows);
	} else {
		for (uint32_t y = 0; y < uv_rows; y++)
			memcpy(dst_uv + (size_t)y * dst_stride,
			       src_uv + (size_t)y * pitch1, uv_row_bytes);
	}

	size_t written = (size_t)dst_stride * (y_rows + uv_rows);
	if (dst_sizeimage > written)
		memset(dst_y + written, 0, dst_sizeimage - written);

	/* Pass full sizeimage so ave_sess_input() takes the direct zero-bounce
	 * fast path rather than treating payload as a narrower-stride frame. */
	*bytesused_out = dst_sizeimage;
	return VA_STATUS_SUCCESS;
}

static VAStatus enc_copy_view_to_mplane_bounce(const struct v4l2r_enc *enc,
					       const struct v4l2r_frame_view *view,
					       struct v4l2r_enc_buf dst[2])
{
	uint32_t sample_bytes = enc->raw_fourcc == V4L2_PIX_FMT_NV12 ? 1 : 2;
	uint32_t dst_stride0 = enc->output_format.fmt.pix_mp.plane_fmt[0].bytesperline;
	uint32_t dst_stride1 = enc->output_format.fmt.pix_mp.plane_fmt[1].bytesperline;
	uint32_t dst_size0 = enc->output_format.fmt.pix_mp.plane_fmt[0].sizeimage;
	uint32_t dst_size1 = enc->output_format.fmt.pix_mp.plane_fmt[1].sizeimage;
	uint32_t y_rows = enc->height;
	uint32_t uv_rows = (enc->height + 1u) / 2;
	size_t y_row_bytes = (size_t)enc->width * sample_bytes;
	size_t uv_row_bytes = ((size_t)enc->width + 1u) / 2 * 2 * sample_bytes;
	unsigned int obj0, obj1;
	uint32_t off0, off1, pitch0, pitch1;
	uint8_t *dst_y = dst[0].addr;
	uint8_t *dst_uv = dst[1].addr;

	if (view->pixelformat != enc->raw_fourcc)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	if (!v4l2r_modifier_is_linear(view->drm_modifier))
		return VA_STATUS_ERROR_INVALID_SURFACE;
	if (!y_rows || !dst_y || !dst_uv || !dst_stride0 || !dst_stride1 ||
	    dst_stride0 < y_row_bytes || dst_stride1 < uv_row_bytes ||
	    dst_size0 > dst[0].size || dst_size1 > dst[1].size ||
	    (uint64_t)dst_stride0 * y_rows > dst[0].size ||
	    (uint64_t)dst_stride1 * uv_rows > dst[1].size)
		return VA_STATUS_ERROR_OPERATION_FAILED;
	if (!view_plane_layout(view, 0, &obj0, &off0, &pitch0) ||
	    !view_plane_layout(view, 1, &obj1, &off1, &pitch1))
		return VA_STATUS_ERROR_OPERATION_FAILED;
	if (obj0 >= view->nb_planes || obj1 >= view->nb_planes ||
	    !view->map[obj0] || !view->map[obj1])
		return VA_STATUS_ERROR_OPERATION_FAILED;
	if (y_row_bytes > pitch0 || uv_row_bytes > pitch1 ||
	    (uint64_t)off0 + (uint64_t)(y_rows - 1) * pitch0 + y_row_bytes >
	    view->plane_size[obj0] ||
	    (uint64_t)off1 + (uint64_t)(uv_rows - 1) * pitch1 + uv_row_bytes >
	    view->plane_size[obj1])
		return VA_STATUS_ERROR_OPERATION_FAILED;

	const uint8_t *src_y = (const uint8_t *)view->map[obj0] + off0;
	const uint8_t *src_uv = (const uint8_t *)view->map[obj1] + off1;

	if (pitch0 == dst_stride0 && y_row_bytes == dst_stride0) {
		memcpy(dst_y, src_y, (size_t)dst_stride0 * y_rows);
	} else {
		for (uint32_t y = 0; y < y_rows; y++)
			memcpy(dst_y + (size_t)y * dst_stride0,
			       src_y + (size_t)y * pitch0, y_row_bytes);
	}
	size_t written_y = (size_t)dst_stride0 * y_rows;
	if (dst_size0 > written_y)
		memset(dst_y + written_y, 0, dst_size0 - written_y);

	if (pitch1 == dst_stride1 && uv_row_bytes == dst_stride1) {
		memcpy(dst_uv, src_uv, (size_t)dst_stride1 * uv_rows);
	} else {
		for (uint32_t y = 0; y < uv_rows; y++)
			memcpy(dst_uv + (size_t)y * dst_stride1,
			       src_uv + (size_t)y * pitch1, uv_row_bytes);
	}
	size_t written_uv = (size_t)dst_stride1 * uv_rows;
	if (dst_size1 > written_uv)
		memset(dst_uv + written_uv, 0, dst_size1 - written_uv);

	return VA_STATUS_SUCCESS;
}

/*
 * Allocate reusable DMA-BUF(s) from the active encoder node matching
 * enc->output_format. Used if a mid-stream surface arrives with a different
 * stride/offset/plane-count after the session already latched DMABUF mode, so
 * we can copy into it and keep encoding without restarting the session.
 */
static VAStatus enc_ensure_dmabuf_bounce(struct v4l2r_context *ctx)
{
	struct v4l2r_enc *enc = ctx->enc;
	const struct v4l2r_encoder *e = &ctx->drv->encoders[enc->encoder_index];
	struct v4l2_format cap_fmt = enc->capture_format;
	struct v4l2_format out_fmt = enc->output_format;
	struct v4l2_requestbuffers req = {0};
	struct v4l2_plane planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_buffer buf = {0};
	unsigned int nb_planes = enc->output_two_plane ? 2 : 1;
	uint32_t want_fourcc = v4l2r_format_pixelformat(&enc->output_format);
	int new_fds[2] = { -1, -1 };
	struct v4l2r_enc_buf new_bufs[2] = {0};
	int fd;

	if (enc->dmabuf_bounce_fd[0] >= 0 && enc->dmabuf_bounce[0].addr &&
	    (!enc->output_two_plane ||
	     (enc->dmabuf_bounce_fd[1] >= 0 && enc->dmabuf_bounce[1].addr)))
		return VA_STATUS_SUCCESS;

	fd = open(e->video_path, O_RDWR | O_CLOEXEC);
	if (fd < 0)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	if (ioctl(fd, VIDIOC_S_FMT, &cap_fmt) < 0 ||
	    ioctl(fd, VIDIOC_S_FMT, &out_fmt) < 0)
		goto fail;

	if (v4l2r_format_pixelformat(&out_fmt) != want_fourcc ||
	    v4l2r_format_width(&out_fmt) != enc->width ||
	    v4l2r_format_height(&out_fmt) != enc->height ||
	    v4l2r_format_num_planes(&out_fmt) != nb_planes)
		goto fail;

	for (unsigned int p = 0; p < nb_planes; p++) {
		uint32_t want_stride = enc->mplane ?
			enc->output_format.fmt.pix_mp.plane_fmt[p].bytesperline :
			enc->output_format.fmt.pix.bytesperline;
		uint32_t got_stride = enc->mplane ?
			out_fmt.fmt.pix_mp.plane_fmt[p].bytesperline :
			out_fmt.fmt.pix.bytesperline;
		if (got_stride != want_stride)
			goto fail;
	}

	req.count = 1;
	req.type = out_fmt.type;
	req.memory = V4L2_MEMORY_MMAP;
	if (ioctl(fd, VIDIOC_REQBUFS, &req) < 0 || !req.count)
		goto fail;

	buf.type = out_fmt.type;
	buf.memory = V4L2_MEMORY_MMAP;
	buf.index = 0;
	if (enc->mplane) {
		buf.length = nb_planes;
		buf.m.planes = planes;
	}
	if (ioctl(fd, VIDIOC_QUERYBUF, &buf) < 0)
		goto fail;

	for (unsigned int p = 0; p < nb_planes; p++) {
		struct v4l2_exportbuffer exp = {0};
		uint32_t want_size = enc->mplane ?
			enc->output_format.fmt.pix_mp.plane_fmt[p].sizeimage :
			enc->output_format.fmt.pix.sizeimage;
		uint32_t length = enc->mplane ? buf.m.planes[p].length : buf.length;
		void *addr;

		if (length < want_size)
			goto fail;

		exp.type = out_fmt.type;
		exp.index = 0;
		exp.plane = p;
		exp.flags = O_RDWR | O_CLOEXEC;
		if (ioctl(fd, VIDIOC_EXPBUF, &exp) < 0)
			goto fail;

		addr = mmap(NULL, length, PROT_READ | PROT_WRITE, MAP_SHARED, exp.fd, 0);
		if (addr == MAP_FAILED) {
			close(exp.fd);
			goto fail;
		}
		new_fds[p] = exp.fd;
		new_bufs[p].addr = addr;
		new_bufs[p].size = length;
		new_bufs[p].offset = 0;
	}

	close(fd);
	for (unsigned int p = 0; p < nb_planes; p++) {
		enc->dmabuf_bounce_fd[p] = new_fds[p];
		enc->dmabuf_bounce[p] = new_bufs[p];
	}
	return VA_STATUS_SUCCESS;

fail:
	for (unsigned int p = 0; p < 2; p++) {
		if (new_bufs[p].addr)
			munmap(new_bufs[p].addr, new_bufs[p].size);
		if (new_fds[p] >= 0)
			close(new_fds[p]);
	}
	close(fd);
	return VA_STATUS_ERROR_ALLOCATION_FAILED;
}

/*
 * Offset of the first Annex-B start code at or after @from, its zero_byte
 * included when it has one, or @len when there is none.
 */
static uint32_t annexb_next_start(const uint8_t *data, uint32_t len, uint32_t from)
{
	for (uint32_t i = from; i + 3 <= len; i++)
		if (!data[i] && !data[i + 1] && data[i + 2] == 1)
			return (i > from && !data[i - 1]) ? i - 1 : i;
	return len;
}

/*
 * Remove filler data NAL units (H.264 type 12, HEVC FD_NUT 38) from an
 * Annex-B access unit in place and return its new length. Filler payload
 * is 0xff bytes and a stop bit, so it never holds a start code.
 */
static uint32_t enc_drop_filler(uint8_t *data, uint32_t len, bool hevc)
{
	uint32_t at = annexb_next_start(data, len, 0);
	uint32_t out = at;

	while (at < len) {
		uint32_t hdr = at + (data[at + 2] == 1 ? 3 : 4);
		uint32_t end = annexb_next_start(data, len, hdr);
		bool filler = hdr < len &&
			      (hevc ? ((data[hdr] >> 1) & 0x3f) == 38 :
				      (data[hdr] & 0x1f) == 12);

		if (!filler) {
			memmove(data + out, data + at, end - at);
			out += end - at;
		}
		at = end;
	}
	return out;
}

static VAStatus enc_store_coded(struct v4l2r_buffer *coded,
				const void *src, uint32_t len)
{
	size_t cap = v4l2r_buffer_bytes(coded);

	if (len > cap) {
		void *grown = realloc(coded->data, len);

		if (!grown)
			return VA_STATUS_ERROR_ALLOCATION_FAILED;
		coded->data = grown;
		coded->element_size = len;
		coded->nb_elements = 1;
	}

	if (len)
		memcpy(coded->data, src, len);

	coded->coded_seg.size = len;
	coded->coded_seg.bit_offset = 0;
	coded->coded_seg.status = 0;
	coded->coded_seg.reserved = 0;
	coded->coded_seg.buf = coded->data;
	coded->coded_seg.next = NULL;
	memset(coded->coded_seg.va_reserved, 0,
	       sizeof(coded->coded_seg.va_reserved));
	return VA_STATUS_SUCCESS;
}

static void close_dup_fds(int fds[VIDEO_MAX_PLANES], unsigned int count)
{
	for (unsigned int i = 0; i < count; i++) {
		if (fds[i] >= 0) {
			close(fds[i]);
			fds[i] = -1;
		}
	}
}

static VAStatus enc_end_picture(struct v4l2r_context *ctx,
				struct v4l2r_readback *rb)
{
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2r_enc *enc = ctx->enc;
	struct v4l2r_surface *src = enc->src_surface;
	VABufferID coded_buf_id = enc->coded_buf_id;
	struct v4l2r_frame_view view;
	struct v4l2r_frame_view local_view = {0};
	int dup_fds[VIDEO_MAX_PLANES];
	unsigned int nb_dup_fds = 0;
	int dmabuf_submit_fd[2] = { -1, -1 };
	uint32_t dmabuf_off[2] = { 0, 0 };
	uint32_t dmabuf_buf_len[2] = { 0, 0 };
	uint32_t mmap_bytesused = 0;
	bool need_start = false;
	struct v4l2_plane cap_planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_plane out_planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_buffer cap_buf = {0};
	struct v4l2_buffer out_buf = {0};
	unsigned int out_idx = 0, cap_idx = 0;
	uint64_t timeout_ms, deadline;
	bool overlap = false;
	bool io_failed = false;
	bool queued = false;
	int io_ret = 0;
	VAStatus status = VA_STATUS_SUCCESS;

	for (unsigned int i = 0; i < VIDEO_MAX_PLANES; i++)
		dup_fds[i] = -1;

	/* --- Phase 1: validate & prepare surface inputs under api_mutex --- */
	if (enc->failed)
		return VA_STATUS_ERROR_OPERATION_FAILED;
	if (!src || !enc->have_pic_param || coded_buf_id == VA_INVALID_ID) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_WARNING, V4L2R_DIAG_CLIENT,
			   "enc-end", 0,
			   "EndPicture without picture parameter or coded buffer");
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	}

	/* Validate coded buffer existence under drv->mutex, then drop the raw
	 * pointer before V4L2 I/O (it will be re-looked up under drv->mutex
	 * after DQBUF so concurrent vaDestroyBuffer cannot cause a UAF). */
	pthread_mutex_lock(&drv->mutex);
	{
		struct v4l2r_buffer *coded = V4L2R_BUFFER(drv, coded_buf_id);
		bool ok = coded && coded->type == VAEncCodedBufferType &&
			  coded->context_id == ctx->id;

		pthread_mutex_unlock(&drv->mutex);
		if (!ok) {
			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_WARNING,
				   V4L2R_DIAG_CLIENT, "enc-end", 0,
				   "coded buffer 0x%08x disappeared before EndPicture",
				   coded_buf_id);
			return VA_STATUS_ERROR_INVALID_BUFFER;
		}
	}

	/* If the input surface came from a decoder/converter (HW transcode),
	 * wait for its pixels before reading or importing it. */
	status = v4l2r_surface_ready(src);
	if (status != VA_STATUS_SUCCESS)
		return status;

	if (!enc->streaming) {
		status = enc_resolve_visible_dims(ctx, src);
		if (status != VA_STATUS_SUCCESS)
			return status;
	}

	/* Unbound surfaces used directly for encode must get linear NV12/P010
	 * backing rather than Apple Interchange AX12/AX03. */
	if (!src->backing && (!src->ctx || src->capture_index < 0)) {
		if (!(src->usage_hint & VA_SURFACE_ATTRIB_USAGE_HINT_DECODER))
			src->usage_hint |= VA_SURFACE_ATTRIB_USAGE_HINT_ENCODER;
		status = v4l2r_surface_alloc_linear_backing(drv, src);
		if (status != VA_STATUS_SUCCESS)
			return status;
	}

	/* First resolve without forcing mmap so a DMABUF zero-copy surface
	 * never pays for a CPU mapping. */
	status = v4l2r_surface_view(drv, src, false, &view);
	if (status != VA_STATUS_SUCCESS)
		return status;

	/* A decoded Apple Interchange frame (HW transcode) is compressed;
	 * the encoder takes its linear copy from the converter. */
	if (view.info && view.info->interchange) {
		struct v4l2r_frame_view compressed = view;

		status = v4l2r_converter_readback(drv, &compressed, &view, rb);
		if (status != VA_STATUS_SUCCESS) {
			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR,
				   V4L2R_DIAG_UNSUPPORTED, "enc-end", 0,
				   "cannot read Apple Interchange %.4s %ux%u back for encode",
				   (const char *)&compressed.pixelformat,
				   compressed.width, compressed.height);
			return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
		}
	}

	if (view.pixelformat != enc->raw_fourcc) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_CLIENT,
			   "enc-end", -EINVAL,
			   "surface pixelformat %.4s does not match encoder %.4s",
			   (const char *)&view.pixelformat,
			   (const char *)&enc->raw_fourcc);
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	}
	if (view.width < enc->width || view.height < enc->height) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_CLIENT,
			   "enc-end", -EINVAL,
			   "surface %ux%u is smaller than encode size %ux%u",
			   view.width, view.height, enc->width, enc->height);
		return VA_STATUS_ERROR_INVALID_SURFACE;
	}
	if (!v4l2r_modifier_is_linear(view.drm_modifier)) {
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR, V4L2R_DIAG_CLIENT,
			   "enc-end", -EINVAL,
			   "non-linear surface modifier 0x%llx cannot be encoded",
			   (unsigned long long)view.drm_modifier);
		return VA_STATUS_ERROR_INVALID_SURFACE;
	}

	if (!enc->streaming) {
		/* Frame 0: duplicate the surface's DMA-BUF fds before dropping
		 * api_mutex so concurrent teardown of a source decode context
		 * cannot invalidate our fds during session startup + I/O. */
		need_start = true;
		local_view = view;
		for (unsigned int k = 0; k < VIDEO_MAX_PLANES; k++)
			local_view.map[k] = NULL;
		for (unsigned int k = 0; k < view.nb_planes; k++) {
			int fd = fcntl(view.dmabuf_fd[k], F_DUPFD_CLOEXEC, 0);

			if (fd < 0) {
				close_dup_fds(dup_fds, nb_dup_fds);
				return VA_STATUS_ERROR_OPERATION_FAILED;
			}
			dup_fds[k] = fd;
			local_view.dmabuf_fd[k] = fd;
			nb_dup_fds = k + 1;
		}
	} else if (enc->output_memory == V4L2_MEMORY_DMABUF) {
		bool direct_ok = false;

		if (enc->output_two_plane) {
			struct enc_dmabuf_mplane_layout mp;

			if (enc_view_dmabuf_mplane_ok(enc, &view, &mp) &&
			    mp.stride[0] ==
				enc->output_format.fmt.pix_mp.plane_fmt[0].bytesperline &&
			    mp.stride[1] ==
				enc->output_format.fmt.pix_mp.plane_fmt[1].bytesperline &&
			    enc_mplane_spans_ok(&mp, &view,
						enc->output_format.fmt.pix_mp.plane_fmt[0].sizeimage,
						enc->output_format.fmt.pix_mp.plane_fmt[1].sizeimage)) {
				int fd0 = fcntl(view.dmabuf_fd[mp.obj[0]],
						F_DUPFD_CLOEXEC, 0);
				int fd1;

				if (fd0 < 0)
					return VA_STATUS_ERROR_OPERATION_FAILED;
				dup_fds[0] = fd0;
				nb_dup_fds = 1;
				if (mp.obj[1] == mp.obj[0]) {
					fd1 = fd0;
				} else {
					fd1 = fcntl(view.dmabuf_fd[mp.obj[1]],
						    F_DUPFD_CLOEXEC, 0);
					if (fd1 < 0) {
						close_dup_fds(dup_fds, nb_dup_fds);
						return VA_STATUS_ERROR_OPERATION_FAILED;
					}
					dup_fds[1] = fd1;
					nb_dup_fds = 2;
				}
				dmabuf_submit_fd[0] = fd0;
				dmabuf_submit_fd[1] = fd1;
				dmabuf_off[0] = mp.off[0];
				dmabuf_off[1] = mp.off[1];
				dmabuf_buf_len[0] = (uint32_t)view.plane_size[mp.obj[0]];
				dmabuf_buf_len[1] = (uint32_t)view.plane_size[mp.obj[1]];
				direct_ok = true;
			}
		} else {
			uint32_t stride = 0;
			uint32_t sizeimage = enc->mplane ?
				enc->output_format.fmt.pix_mp.plane_fmt[0].sizeimage :
				enc->output_format.fmt.pix.sizeimage;

			if (enc_view_dmabuf_ok(enc, &view, &dmabuf_off[0], &stride) &&
			    stride == v4l2r_format_bytesperline(&enc->output_format) &&
			    (uint64_t)dmabuf_off[0] + sizeimage <= view.plane_size[0]) {
				int fd = fcntl(view.dmabuf_fd[0], F_DUPFD_CLOEXEC, 0);

				if (fd < 0)
					return VA_STATUS_ERROR_OPERATION_FAILED;
				dup_fds[0] = fd;
				nb_dup_fds = 1;
				dmabuf_submit_fd[0] = fd;
				dmabuf_buf_len[0] = view.plane_size[0];
				direct_ok = true;
			}
		}

		if (!direct_ok) {
			/* Mid-stream layout change: bounce through reusable
			 * encoder-allocated DMA-BUF(s) matching the active queue
			 * instead of failing the frame or restarting the session. */
			status = enc_ensure_dmabuf_bounce(ctx);
			if (status != VA_STATUS_SUCCESS)
				return status;
			/* The readback copy is mapped already. */
			status = rb->map ? VA_STATUS_SUCCESS :
				 v4l2r_surface_view(drv, src, true, &view);
			if (status != VA_STATUS_SUCCESS)
				return status;
			if (enc->output_two_plane) {
				status = enc_copy_view_to_mplane_bounce(
					enc, &view, enc->dmabuf_bounce);
				if (status != VA_STATUS_SUCCESS)
					return status;
				for (unsigned int p = 0; p < 2; p++) {
					dmabuf_submit_fd[p] = enc->dmabuf_bounce_fd[p];
					dmabuf_off[p] = 0;
					dmabuf_buf_len[p] = enc->dmabuf_bounce[p].size;
				}
			} else {
				status = enc_copy_view_to_mmap(enc, &view,
							       &enc->dmabuf_bounce[0],
							       &mmap_bytesused);
				if (status != VA_STATUS_SUCCESS)
					return status;
				dmabuf_submit_fd[0] = enc->dmabuf_bounce_fd[0];
				dmabuf_off[0] = 0;
				dmabuf_buf_len[0] = enc->dmabuf_bounce[0].size;
			}
		}
	} else {
		/* Steady-state MMAP path: copy pixels into the next OUTPUT
		 * buffer while holding api_mutex (keeps surface maps cached
		 * and avoids touching surface/capture state unlocked). */
		out_idx = enc->next_out_buf;
		status = rb->map ? VA_STATUS_SUCCESS :
			 v4l2r_surface_view(drv, src, true, &view);
		if (status != VA_STATUS_SUCCESS)
			return status;
		status = enc_copy_view_to_mmap(enc, &view,
					       &enc->out_bufs[out_idx],
					       &mmap_bytesused);
		if (status != VA_STATUS_SUCCESS)
			return status;
	}

	/* --- Phase 2: blocking V4L2 session start + encode outside api_mutex --- */
	enc->io_active = true;
	overlap = v4l2r_api_unlock_blocking(drv);

	if (need_start) {
		io_ret = enc_start_session(ctx, &local_view);
		if (io_ret < 0) {
			io_failed = true;
			goto phase3;
		}
		if (enc->output_memory == V4L2_MEMORY_DMABUF) {
			if (enc->output_two_plane) {
				struct enc_dmabuf_mplane_layout mp;

				if (!enc_view_dmabuf_mplane_ok(enc, &local_view, &mp)) {
					status = VA_STATUS_ERROR_INVALID_SURFACE;
					goto phase3;
				}
				for (unsigned int p = 0; p < 2; p++) {
					dmabuf_submit_fd[p] = local_view.dmabuf_fd[mp.obj[p]];
					dmabuf_off[p] = mp.off[p];
					dmabuf_buf_len[p] = (uint32_t)local_view.plane_size[mp.obj[p]];
				}
			} else {
				uint32_t stride = 0;

				if (!enc_view_dmabuf_ok(enc, &local_view,
							&dmabuf_off[0], &stride)) {
					status = VA_STATUS_ERROR_INVALID_SURFACE;
					goto phase3;
				}
				dmabuf_submit_fd[0] = local_view.dmabuf_fd[0];
				dmabuf_buf_len[0] = local_view.plane_size[0];
			}
		} else {
			unsigned int mapped = 0;

			out_idx = enc->next_out_buf;
			for (unsigned int k = 0; k < local_view.nb_planes; k++) {
				void *addr = mmap(NULL, local_view.plane_size[k],
						  PROT_READ, MAP_SHARED,
						  local_view.dmabuf_fd[k], 0);
				if (addr == MAP_FAILED) {
					status = VA_STATUS_ERROR_OPERATION_FAILED;
					break;
				}
				local_view.map[k] = addr;
				mapped = k + 1;
			}
			if (status == VA_STATUS_SUCCESS)
				status = enc_copy_view_to_mmap(enc, &local_view,
							       &enc->out_bufs[out_idx],
							       &mmap_bytesused);
			for (unsigned int k = 0; k < mapped; k++) {
				munmap(local_view.map[k], local_view.plane_size[k]);
				local_view.map[k] = NULL;
			}
			if (status != VA_STATUS_SUCCESS)
				goto phase3;
		}
	} else {
		/* Live per-frame updates supported by Apple AVE. */
		if ((enc->rc_mode == VA_RC_CBR || enc->rc_mode == VA_RC_VBR) &&
		    !enc->bitrate_unsupported) {
			uint32_t br = clamp_u32(enc->bitrate,
						V4L2R_ENC_MIN_BITRATE,
						enc_max_bitrate(ctx));

			if (br != enc->last_applied_bitrate &&
			    br != enc->last_rejected_bitrate) {
				int br_ret = enc_set_ctrl(enc->fd,
							  V4L2_CID_MPEG_VIDEO_BITRATE,
							  (int32_t)br);

				if (br_ret == 0) {
					enc->last_applied_bitrate = br;
					enc->last_rejected_bitrate = 0;
				} else if (br_ret == -ENOTTY ||
					   br_ret == -EOPNOTSUPP) {
					enc->bitrate_unsupported = true;
				} else if (br_ret == -EINVAL) {
					if (!enc->last_applied_bitrate)
						enc->bitrate_unsupported = true;
					else
						enc->last_rejected_bitrate = br;
				}
			}
		}
		bool periodic_idr = !enc->gop_phase_shifted &&
			enc->applied_gop_size > 0 &&
			(enc->frame_count % enc->applied_gop_size) == 0;
		bool force_hevc_cqp_idr = false;
#ifdef V4L2_PIX_FMT_HEVC
		/* In HEVC CQP mode, AVE emits a CRA (NAL 21) at automatic GOP
		 * boundaries unless FORCE_KEY_FRAME is sent explicitly. Honor
		 * explicit IDR requests without marking the GOP phase shifted. */
		force_hevc_cqp_idr = enc->idr_requested &&
			enc->rc_mode == VA_RC_CQP &&
			enc->coded_fourcc == V4L2_PIX_FMT_HEVC;
#endif
		if (enc->force_keyframe && enc->frame_count > 0 &&
		    !enc->force_keyframe_unsupported &&
		    (!periodic_idr || force_hevc_cqp_idr)) {
			int fk_ret = enc_set_ctrl(
				enc->fd, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0);
			if (fk_ret == 0) {
				if (!periodic_idr)
					enc->gop_phase_shifted = true;
			} else if (fk_ret == -EOPNOTSUPP || fk_ret == -ENOTTY) {
				enc->force_keyframe_unsupported = true;
				v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_INFO,
					   V4L2R_DIAG_UNSUPPORTED,
					   "enc-force-keyframe", fk_ret,
					   "V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME unsupported; "
					   "skipping further mid-GOP keyframe requests");
			}
		}
	}

	/* Advance ring indices only once all pre-QBUF checks have passed. */
	out_idx = enc->next_out_buf;
	enc->next_out_buf = (enc->next_out_buf + 1) % enc->nb_out_bufs;
	cap_idx = enc->next_cap_buf;
	enc->next_cap_buf = (enc->next_cap_buf + 1) % enc->nb_cap_bufs;

	out_buf.type = enc->output_format.type;
	out_buf.memory = enc->output_memory;
	out_buf.index = out_idx;
	out_buf.timestamp.tv_sec = (time_t)(enc->frame_count / 1000000ull);
	out_buf.timestamp.tv_usec = (suseconds_t)(enc->frame_count % 1000000ull);

	if (enc->output_memory == V4L2_MEMORY_DMABUF) {
		if (enc->mplane && enc->output_two_plane) {
			for (unsigned int p = 0; p < 2; p++) {
				uint32_t sz = enc->output_format.fmt.pix_mp.plane_fmt[p].sizeimage;

				out_planes[p].m.fd = dmabuf_submit_fd[p];
				out_planes[p].data_offset = dmabuf_off[p];
				out_planes[p].length = dmabuf_buf_len[p];
				out_planes[p].bytesused = dmabuf_off[p] + sz;
			}
			out_buf.length = 2;
			out_buf.m.planes = out_planes;
		} else if (enc->mplane) {
			uint32_t sizeimage = enc->output_format.fmt.pix_mp.plane_fmt[0].sizeimage;

			out_planes[0].m.fd = dmabuf_submit_fd[0];
			out_planes[0].data_offset = dmabuf_off[0];
			out_planes[0].length = dmabuf_buf_len[0];
			out_planes[0].bytesused = dmabuf_off[0] + sizeimage;
			out_buf.length = 1;
			out_buf.m.planes = out_planes;
		} else {
			uint32_t sizeimage = enc->output_format.fmt.pix.sizeimage;

			out_buf.m.fd = dmabuf_submit_fd[0];
			out_buf.length = dmabuf_buf_len[0];
			out_buf.bytesused = sizeimage;
		}
	} else {
		if (enc->mplane) {
			out_planes[0].length = enc->out_bufs[out_idx].size;
			out_planes[0].bytesused = mmap_bytesused;
			out_buf.length = 1;
			out_buf.m.planes = out_planes;
		} else {
			out_buf.length = enc->out_bufs[out_idx].size;
			out_buf.bytesused = mmap_bytesused;
		}
	}

	/* Queue CAPTURE buffer, then OUTPUT buffer. */
	cap_buf.type = enc->capture_format.type;
	cap_buf.memory = V4L2_MEMORY_MMAP;
	cap_buf.index = cap_idx;
	if (enc->mplane) {
		cap_planes[0].length = enc->cap_bufs[cap_idx].size;
		cap_buf.length = 1;
		cap_buf.m.planes = cap_planes;
	} else {
		cap_buf.length = enc->cap_bufs[cap_idx].size;
	}

	if (ioctl(enc->fd, VIDIOC_QBUF, &cap_buf) < 0) {
		io_ret = -errno;
		io_failed = true;
		goto phase3;
	}
	if (ioctl(enc->fd, VIDIOC_QBUF, &out_buf) < 0) {
		io_ret = -errno;
		io_failed = true;
		goto phase3;
	}

	timeout_ms = enc->frame_count == 0 ? V4L2R_ENC_FIRST_TIMEOUT_MS :
					     V4L2R_ENC_FRAME_TIMEOUT_MS;
	deadline = v4l2r_now_ns() + timeout_ms * 1000000ull;
	queued = true;

phase3:
	/* QBUF took the kernel's own reference on an imported source. */
	close_dup_fds(dup_fds, nb_dup_fds);
	v4l2r_api_relock_blocking(drv, overlap);

	if (io_failed) {
		enc->failed = true;
		if (need_start) {
			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR,
				   v4l2r_diag_errno_category(io_ret),
				   "enc-start", io_ret,
				   "failed to start V4L2 encoder session: %s",
				   strerror(-io_ret));
		} else {
			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR,
				   v4l2r_diag_errno_category(io_ret),
				   "enc-frame", io_ret,
				   "V4L2 encode failed on frame %llu: %s",
				   (unsigned long long)enc->frame_count,
				   strerror(-io_ret));
		}
		enc_stop_and_close(drv, enc);
		status = (need_start && io_ret == -ENOMEM) ?
			 VA_STATUS_ERROR_ALLOCATION_FAILED :
			 VA_STATUS_ERROR_OPERATION_FAILED;
	} else if (queued) {
		/* Return with the frame on the engine. The coded data is
		 * collected by v4l2r_enc_finish(), so a client can queue frames
		 * on other contexts meanwhile and they encode in parallel. */
		struct v4l2r_buffer *coded;

		enc->pending = true;
		enc->pending_coded_id = coded_buf_id;
		enc->pending_src_id = src->id;
		enc->pending_deadline = deadline;
		pthread_mutex_lock(&drv->mutex);
		coded = V4L2R_BUFFER(drv, coded_buf_id);
		if (coded && coded->type == VAEncCodedBufferType) {
			coded->enc_pending = true;
			coded->coded_seg.size = 0;
		}
		pthread_mutex_unlock(&drv->mutex);
	}

	enc->io_active = false;
	pthread_cond_broadcast(&enc->io_cond);
	pthread_cond_broadcast(&drv->enc_cond);
	return status;
}

/* Drop the queued frame's busy marks on its source surface and coded
 * buffer, and wake the threads waiting for them. */
static void enc_clear_pending(struct v4l2r_context *ctx)
{
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2r_enc *enc = ctx->enc;
	struct v4l2r_buffer *coded;

	if (!enc->pending)
		return;
	enc->pending = false;
	pthread_mutex_lock(&drv->mutex);
	coded = V4L2R_BUFFER(drv, enc->pending_coded_id);
	if (coded && coded->type == VAEncCodedBufferType &&
	    coded->context_id == ctx->id)
		coded->enc_pending = false;
	pthread_mutex_unlock(&drv->mutex);
	pthread_cond_broadcast(&drv->enc_cond);
}

VAStatus v4l2r_enc_finish(struct v4l2r_context *ctx)
{
	struct v4l2r_driver *drv = ctx->drv;
	struct v4l2r_enc *enc = ctx->enc;
	struct v4l2_plane cap_planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_plane out_planes[VIDEO_MAX_PLANES] = {0};
	struct v4l2_buffer cap_buf = {0};
	struct v4l2_buffer out_buf = {0};
	uint32_t coded_off = 0, coded_used = 0;
	VABufferID coded_buf_id;
	VAStatus status = VA_STATUS_SUCCESS;
	bool overlap;
	int io_ret;

	if (!enc || !enc->pending)
		return VA_STATUS_SUCCESS;
	coded_buf_id = enc->pending_coded_id;

	/* Blocking dequeue outside api_mutex, as in EndPicture. */
	enc->io_active = true;
	overlap = v4l2r_api_unlock_blocking(drv);

	/* Dequeue the encoded CAPTURE access unit. */
	cap_buf.type = enc->capture_format.type;
	cap_buf.memory = V4L2_MEMORY_MMAP;
	if (enc->mplane) {
		cap_buf.length = 1;
		cap_buf.m.planes = cap_planes;
	}
	io_ret = enc_dequeue_until(enc->fd, &cap_buf, POLLIN,
				   enc->pending_deadline);

	/* Dequeue the OUTPUT buffer (on Apple AVE, ave_deliver() marks src
	 * done right before dst, so POLLOUT is already ready). */
	if (io_ret == 0) {
		out_buf.type = enc->output_format.type;
		out_buf.memory = enc->output_memory;
		if (enc->mplane) {
			out_buf.length = enc->output_two_plane ? 2 : 1;
			out_buf.m.planes = out_planes;
		}
		io_ret = enc_dequeue_until(enc->fd, &out_buf, POLLOUT,
					   enc->pending_deadline);
	}

	if (io_ret == 0 &&
	    ((cap_buf.flags & V4L2_BUF_FLAG_ERROR) ||
	     (out_buf.flags & V4L2_BUF_FLAG_ERROR) ||
	     cap_buf.index >= enc->nb_cap_bufs))
		io_ret = -EIO;

	if (io_ret == 0) {
		coded_off = enc->mplane ? cap_planes[0].data_offset : 0;
		coded_used = enc->mplane ? cap_planes[0].bytesused :
					   cap_buf.bytesused;
		if (coded_off > coded_used ||
		    coded_used > enc->cap_bufs[cap_buf.index].size)
			io_ret = -EPROTO;
	}

	v4l2r_api_relock_blocking(drv, overlap);

	if (io_ret < 0) {
		enc->failed = true;
		v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_ERROR,
			   v4l2r_diag_errno_category(io_ret),
			   "enc-frame", io_ret,
			   "V4L2 encode failed on frame %llu: %s",
			   (unsigned long long)enc->frame_count,
			   strerror(-io_ret));
		enc_stop_and_close(drv, enc);
		status = VA_STATUS_ERROR_OPERATION_FAILED;
	} else {
		struct v4l2r_enc_buf *cb = &enc->cap_bufs[cap_buf.index];

		enc->frame_count++;
		/* Re-lookup coded_buf_id under drv->mutex and store the
		 * bitstream while holding drv->mutex so concurrent
		 * vaDestroyBuffer/vaMapBuffer/vaBufferSetNumElements cannot
		 * race with realloc() or free(). */
		pthread_mutex_lock(&drv->mutex);
		struct v4l2r_buffer *coded = V4L2R_BUFFER(drv, coded_buf_id);

		/* A buffer without the flag is a later one that reuses the ID
		 * of the destroyed coded buffer. */
		if (!coded || coded->type != VAEncCodedBufferType ||
		    coded->context_id != ctx->id || !coded->enc_pending) {
			pthread_mutex_unlock(&drv->mutex);
			v4l2r_diag(ctx, V4L2R_DIAG_LEVEL_WARNING,
				   V4L2R_DIAG_CLIENT, "enc-end", 0,
				   "coded buffer 0x%08x destroyed during encode",
				   coded_buf_id);
			status = VA_STATUS_ERROR_INVALID_BUFFER;
		} else {
			coded->enc_pending = false;
			status = enc_store_coded(coded,
						 (const uint8_t *)cb->addr + coded_off,
						 coded_used - coded_off);
			/* CBR pads frames up to the rate with filler data; a
			 * client that disabled bit stuffing does not want it
			 * sent. The rate control itself is unchanged. */
			if (status == VA_STATUS_SUCCESS && enc->drop_filler &&
			    enc->rc_mode == VA_RC_CBR)
				coded->coded_seg.size =
					enc_drop_filler(coded->data,
							coded->coded_seg.size,
							profile_is_hevc(ctx->profile));
			pthread_mutex_unlock(&drv->mutex);
		}
	}

	enc_clear_pending(ctx);
	enc->io_active = false;
	pthread_cond_broadcast(&enc->io_cond);
	pthread_cond_broadcast(&drv->enc_cond);
	return status;
}

/* A context whose I/O is running on another thread, or which is being
 * destroyed, cannot be finished here: wait for that thread instead. */
static bool enc_finish_blocked(const struct v4l2r_context *ctx)
{
	return ctx->enc->io_active || ctx->enc->destroying;
}

/* An encode context with a queued frame reading one of @ids. */
static struct v4l2r_context *enc_find_reader(struct v4l2r_driver *drv,
					     const VASurfaceID *ids, int count)
{
	struct v4l2r_context *ctx, *found = NULL;
	unsigned int iter = 0;

	pthread_mutex_lock(&drv->mutex);
	while (!found && (ctx = v4l2r_handles_next(&drv->contexts, &iter, NULL))) {
		if (!ctx->enc || !ctx->enc->pending)
			continue;
		for (int i = 0; i < count; i++) {
			if (ctx->enc->pending_src_id == ids[i]) {
				found = ctx;
				break;
			}
		}
	}
	pthread_mutex_unlock(&drv->mutex);
	return found;
}

VAStatus v4l2r_enc_sync_surfaces(struct v4l2r_driver *drv,
				 const VASurfaceID *ids, int count)
{
	VAStatus result = VA_STATUS_SUCCESS;
	struct v4l2r_context *ctx;

	if (count <= 0 || !ids)
		return VA_STATUS_SUCCESS;
	/* Re-scan after every wait or collection: both drop api_mutex. */
	while ((ctx = enc_find_reader(drv, ids, count))) {
		if (enc_finish_blocked(ctx)) {
			v4l2r_api_cond_wait(drv, &drv->enc_cond);
			continue;
		}
		VAStatus status = v4l2r_enc_finish(ctx);

		if (result == VA_STATUS_SUCCESS)
			result = status;
	}
	return result;
}

void v4l2r_enc_sync_context(struct v4l2r_driver *drv, VAContextID id)
{
	struct v4l2r_context *ctx = V4L2R_CONTEXT_GET(drv, id);

	/* With its I/O running elsewhere, BeginPicture fails on io_active. */
	if (ctx && ctx->enc && ctx->enc->pending && !enc_finish_blocked(ctx))
		(void)v4l2r_enc_finish(ctx);
}

void v4l2r_enc_sync_begin(struct v4l2r_driver *drv, VAContextID context,
			  VASurfaceID target)
{
	struct v4l2r_context *ctx = V4L2R_CONTEXT_GET(drv, context);

	if (!ctx)
		return;
	/* An encode context only reads its source, so other encodes of the
	 * same surface may continue; a decode or VPP target is written. */
	if (ctx->enc)
		v4l2r_enc_sync_context(drv, context);
	else
		(void)v4l2r_enc_sync_surfaces(drv, &target, 1);
}

VAStatus v4l2r_enc_sync_coded(struct v4l2r_driver *drv, VABufferID id)
{
	for (;;) {
		struct v4l2r_context *ctx = NULL;
		struct v4l2r_buffer *buf;

		pthread_mutex_lock(&drv->mutex);
		buf = V4L2R_BUFFER(drv, id);
		if (buf && buf->enc_pending)
			ctx = V4L2R_CONTEXT(drv, buf->context_id);
		pthread_mutex_unlock(&drv->mutex);

		if (!ctx || !ctx->enc || !ctx->enc->pending ||
		    ctx->enc->pending_coded_id != id)
			return VA_STATUS_SUCCESS;
		if (!enc_finish_blocked(ctx))
			return v4l2r_enc_finish(ctx);
		v4l2r_api_cond_wait(drv, &drv->enc_cond);
	}
}

VAStatus v4l2r_enc_end_picture(struct v4l2r_context *ctx)
{
	struct v4l2r_readback rb = V4L2R_READBACK_INIT;
	VAStatus status = enc_end_picture(ctx, &rb);

	/* A queued DMABUF holds its own reference to the copy. */
	v4l2r_converter_readback_release(&rb);
	return status;
}
