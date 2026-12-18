/*
 * VA buffer objects.
 *
 * Parameter buffers are plain heap allocations; bitstream data is copied
 * exactly once, straight into the mmap()ed V4L2 OUTPUT buffer, when the
 * codec backend processes it at RenderPicture time.
 *
 * Copyright (C) 2026 Ondrej Jirman <megi@xff.cz>
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

#include "v4l2_request.h"

VAStatus v4l2r_CreateBuffer(VADriverContextP va_ctx, VAContextID context_id,
			    VABufferType type, unsigned int size,
			    unsigned int num_elements, void *data,
			    VABufferID *buf_id)
{
	V4L2R_OVERLAP_UNLOCKED();
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_buffer *buffer;
	VABufferID id;

	if (!buf_id || !size || !num_elements || (size_t)num_elements > SIZE_MAX / size)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	switch (type) {
	case VAPictureParameterBufferType:
	case VAIQMatrixBufferType:
	case VASliceParameterBufferType:
	case VASliceDataBufferType:
	case VAProbabilityBufferType:
	case VAImageBufferType:
	case VAProcPipelineParameterBufferType:
	case VAEncCodedBufferType:
	case VAEncSequenceParameterBufferType:
	case VAEncPictureParameterBufferType:
	case VAEncSliceParameterBufferType:
	case VAEncPackedHeaderParameterBufferType:
	case VAEncPackedHeaderDataBufferType:
	case VAEncMiscParameterBufferType:
	case VAQMatrixBufferType:
		break;
	default:
		return VA_STATUS_ERROR_UNSUPPORTED_BUFFERTYPE;
	}

	void *buf_data = (type == VAEncCodedBufferType && !data) ?
			 calloc(num_elements, size) :
			 malloc((size_t)size * num_elements);
	if (!buf_data)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;

	if (data)
		memcpy(buf_data, data, (size_t)size * num_elements);

	pthread_mutex_lock(&drv->mutex);
	/* Image storage is allocated internally, independently of a context. */
	if (type != VAImageBufferType && !V4L2R_CONTEXT(drv, context_id)) {
		pthread_mutex_unlock(&drv->mutex);
		free(buf_data);
		return VA_STATUS_ERROR_INVALID_CONTEXT;
	}
	id = v4l2r_handles_alloc(&drv->buffers, sizeof(*buffer));
	buffer = V4L2R_BUFFER(drv, id);
	if (!buffer) {
		pthread_mutex_unlock(&drv->mutex);
		free(buf_data);
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	}

	buffer->context_id = type == VAImageBufferType ? VA_INVALID_ID : context_id;
	buffer->type = type;
	buffer->element_size = size;
	buffer->nb_elements = num_elements;
	buffer->data = buf_data;

	if (type == VAEncCodedBufferType) {
		buffer->coded_seg.size = 0;
		buffer->coded_seg.bit_offset = 0;
		buffer->coded_seg.status = 0;
		buffer->coded_seg.reserved = 0;
		buffer->coded_seg.buf = buffer->data;
		buffer->coded_seg.next = NULL;
	}
	pthread_mutex_unlock(&drv->mutex);

	*buf_id = id;
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_BufferSetNumElements(VADriverContextP va_ctx, VABufferID buf_id,
				    unsigned int num_elements)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_buffer *buffer;
	VAStatus status = VA_STATUS_SUCCESS;

	pthread_mutex_lock(&drv->mutex);
	buffer = V4L2R_BUFFER(drv, buf_id);
	if (!buffer || buffer->derived || buffer->image_owned) {
		status = VA_STATUS_ERROR_INVALID_BUFFER;
		goto out;
	}
	/* realloc(ptr, 0) may free ptr and return NULL; retaining it would
	 * leave MapBuffer/DestroyBuffer using an already-freed allocation. */
	if (!num_elements || (size_t)num_elements > SIZE_MAX / buffer->element_size) {
		status = VA_STATUS_ERROR_INVALID_PARAMETER;
		goto out;
	}

	if (num_elements != buffer->nb_elements) {
		void *data = realloc(buffer->data,
				     (size_t)buffer->element_size * num_elements);
		if (!data) {
			status = VA_STATUS_ERROR_ALLOCATION_FAILED;
			goto out;
		}
		buffer->data = data;
		buffer->nb_elements = num_elements;
		if (buffer->type == VAEncCodedBufferType) {
			size_t cap = v4l2r_buffer_bytes(buffer);

			buffer->coded_seg.buf = buffer->data;
			if (buffer->coded_seg.size > cap)
				buffer->coded_seg.size = (uint32_t)cap;
		}
	}

out:
	pthread_mutex_unlock(&drv->mutex);
	return status;
}

VAStatus v4l2r_MapBuffer(VADriverContextP va_ctx, VABufferID buf_id, void **pbuf)
{
	V4L2R_OVERLAP_UNLOCKED();
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_buffer *buffer;

	if (!pbuf)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	pthread_mutex_lock(&drv->mutex);
	buffer = V4L2R_BUFFER(drv, buf_id);
	if (buffer && buffer->enc_pending) {
		/* The frame is still on the encoder: collect it under
		 * api_mutex, taken after drv->mutex is dropped (lock order). */
		VAStatus status;

		pthread_mutex_unlock(&drv->mutex);
		pthread_mutex_lock(&drv->api_mutex);
		status = v4l2r_enc_sync_coded(drv, buf_id);
		pthread_mutex_unlock(&drv->api_mutex);
		if (status != VA_STATUS_SUCCESS)
			return status;
		pthread_mutex_lock(&drv->mutex);
		buffer = V4L2R_BUFFER(drv, buf_id);
	}
	if (!buffer) {
		pthread_mutex_unlock(&drv->mutex);
		return VA_STATUS_ERROR_INVALID_BUFFER;
	}

	if (buffer->type == VAEncCodedBufferType) {
		buffer->coded_seg.buf = buffer->data;
		*pbuf = &buffer->coded_seg;
	} else {
		if (buffer->derived && buffer->derived_surface &&
		    buffer->derived_surface->backing)
			buffer->derived_surface->backing->derive_probe = false;
		*pbuf = buffer->data;
	}
	pthread_mutex_unlock(&drv->mutex);
	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_UnmapBuffer(VADriverContextP va_ctx, VABufferID buf_id)
{
	V4L2R_OVERLAP_UNLOCKED();
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_buffer *buffer;

	buffer = V4L2R_BUFFER_GET(drv, buf_id);
	if (!buffer)
		return VA_STATUS_ERROR_INVALID_BUFFER;

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_DestroyBuffer(VADriverContextP va_ctx, VABufferID buf_id)
{
	V4L2R_OVERLAP_UNLOCKED();
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_buffer *buffer;

	pthread_mutex_lock(&drv->mutex);
	buffer = V4L2R_BUFFER(drv, buf_id);
	if (!buffer || buffer->image_owned) {
		pthread_mutex_unlock(&drv->mutex);
		return VA_STATUS_ERROR_INVALID_BUFFER;
	}

	if (buffer->derived)
		munmap(buffer->data, v4l2r_buffer_bytes(buffer));
	else
		free(buffer->data);

	v4l2r_handles_free(&drv->buffers, buf_id);
	pthread_mutex_unlock(&drv->mutex);

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_BufferInfo(VADriverContextP va_ctx, VABufferID buf_id,
			  VABufferType *type, unsigned int *size,
			  unsigned int *num_elements)
{
	struct v4l2r_driver *drv = v4l2r_driver(va_ctx);
	struct v4l2r_buffer *buffer;

	pthread_mutex_lock(&drv->mutex);
	buffer = V4L2R_BUFFER(drv, buf_id);
	if (!buffer) {
		pthread_mutex_unlock(&drv->mutex);
		return VA_STATUS_ERROR_INVALID_BUFFER;
	}

	if (type)
		*type = buffer->type;
	if (size)
		*size = buffer->element_size;
	if (num_elements)
		*num_elements = buffer->nb_elements;
	pthread_mutex_unlock(&drv->mutex);

	return VA_STATUS_SUCCESS;
}

VAStatus v4l2r_AcquireBufferHandle(VADriverContextP va_ctx, VABufferID buf_id,
				   VABufferInfo *buf_info)
{
	(void)va_ctx; (void)buf_id; (void)buf_info;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}

VAStatus v4l2r_ReleaseBufferHandle(VADriverContextP va_ctx, VABufferID buf_id)
{
	(void)va_ctx; (void)buf_id;
	return VA_STATUS_ERROR_UNIMPLEMENTED;
}
