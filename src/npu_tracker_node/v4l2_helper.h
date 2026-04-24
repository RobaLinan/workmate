/* v4l2_helper.h */
#ifndef _V4L2_HELPER_H_
#define _V4L2_HELPER_H_

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/videodev2.h>

#define BUFFER_COUNT 4

typedef struct {
    void *start;
    size_t length;
} v4l2_buffer_t;

typedef struct {
    int fd;
    v4l2_buffer_t buffers[BUFFER_COUNT];
    int width;
    int height;
} v4l2_ctx_t;

// 打开摄像头并初始化
static int v4l2_init(v4l2_ctx_t *ctx, const char *device, int width, int height) {
    ctx->fd = open(device, O_RDWR);
    if (ctx->fd < 0) return -1;
    ctx->width = width;
    ctx->height = height;

    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; // RK3588 通常用 Multi-planar API
    fmt.fmt.pix_mp.width = width;
    fmt.fmt.pix_mp.height = height;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12; // 强制使用 NV12
    fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    
    // 如果设置 MPLANE 失败，尝试 fallback 到普通 CAPTURE (兼容性)
    if (ioctl(ctx->fd, VIDIOC_S_FMT, &fmt) < 0) {
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = width;
        fmt.fmt.pix.height = height;
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_NV12;
        if (ioctl(ctx->fd, VIDIOC_S_FMT, &fmt) < 0) {
            perror("Setting Pixel Format");
            return -1;
        }
    }

    struct v4l2_requestbuffers req = {0};
    req.count = BUFFER_COUNT;
    req.type = fmt.type;
    req.memory = V4L2_MEMORY_MMAP;
    ioctl(ctx->fd, VIDIOC_REQBUFS, &req);

    for (int i = 0; i < BUFFER_COUNT; ++i) {
        struct v4l2_buffer buf = {0};
        struct v4l2_plane planes[1];
        buf.type = fmt.type;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE == fmt.type) {
             buf.m.planes = planes;
             buf.length = 1;
        }

        ioctl(ctx->fd, VIDIOC_QUERYBUF, &buf);

        if (V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE == fmt.type) {
             ctx->buffers[i].length = buf.m.planes[0].length;
             ctx->buffers[i].start = mmap(NULL, buf.m.planes[0].length, PROT_READ | PROT_WRITE, MAP_SHARED, ctx->fd, buf.m.planes[0].m.mem_offset);
        } else {
             ctx->buffers[i].length = buf.length;
             ctx->buffers[i].start = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, ctx->fd, buf.m.offset);
        }
    }
    
    enum v4l2_buf_type type = (enum v4l2_buf_type)fmt.type;
    ioctl(ctx->fd, VIDIOC_STREAMON, &type);
    
    // 把所有缓冲入队
    for (int i = 0; i < BUFFER_COUNT; i++) {
        struct v4l2_buffer buf = {0};
        struct v4l2_plane planes[1];
        buf.type = fmt.type;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE == fmt.type) {
             buf.m.planes = planes;
             buf.length = 1;
        }
        ioctl(ctx->fd, VIDIOC_QBUF, &buf);
    }
    return 0;
}

// 抓取一帧
static void* v4l2_get_frame(v4l2_ctx_t *ctx, int *index) {
    struct v4l2_buffer buf = {0};
    struct v4l2_plane planes[1];
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; // 假设是 MPLANE
    buf.memory = V4L2_MEMORY_MMAP;
    buf.m.planes = planes;
    buf.length = 1;

    // 尝试出队
    if (ioctl(ctx->fd, VIDIOC_DQBUF, &buf) < 0) {
        // 尝试非 MPLANE
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if(ioctl(ctx->fd, VIDIOC_DQBUF, &buf) < 0) return NULL;
    }
    
    *index = buf.index;
    return ctx->buffers[buf.index].start;
}

// 归还缓冲
static void v4l2_release_frame(v4l2_ctx_t *ctx, int index) {
    struct v4l2_buffer buf = {0};
    struct v4l2_plane planes[1];
    // 这里简化处理，假设初始化成功的是 MPLANE (RK3588 vicap 默认)
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; 
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = index;
    buf.m.planes = planes;
    buf.length = 1;
    
    if (ioctl(ctx->fd, VIDIOC_QBUF, &buf) < 0) {
        // fallback
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ioctl(ctx->fd, VIDIOC_QBUF, &buf);
    }
}

#endif
