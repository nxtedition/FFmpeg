/*
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#include <inttypes.h>
#include <stdio.h>

#include "libavutil/adler32.h"
#include "libavutil/frame.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/opt.h"
#include "libavutil/pixdesc.h"
#include "libswscale/swscale.h"

#define WIDTH  257
#define HEIGHT 256

static AVFrame *alloc_frame(enum AVPixelFormat format)
{
    AVFrame *frame = av_frame_alloc();
    if (!frame)
        return NULL;
    frame->format = format;
    frame->width = WIDTH;
    frame->height = HEIGHT;
    frame->colorspace = AVCOL_SPC_RGB;
    frame->color_range = AVCOL_RANGE_JPEG;
    if (av_frame_get_buffer(frame, 32) < 0)
        av_frame_free(&frame);
    return frame;
}

static void flip_frame(AVFrame *frame)
{
    for (int p = 0; p < 4 && frame->data[p]; p++) {
        frame->data[p] += (HEIGHT - 1) * frame->linesize[p];
        frame->linesize[p] = -frame->linesize[p];
    }
}

static int test(enum AVPixelFormat src_fmt, enum AVPixelFormat dst_fmt, int mode)
{
    const AVPixFmtDescriptor *sd = av_pix_fmt_desc_get(src_fmt);
    const AVPixFmtDescriptor *dd = av_pix_fmt_desc_get(dst_fmt);
    const int src_planes = av_pix_fmt_count_planes(src_fmt);
    const int dst_planes = av_pix_fmt_count_planes(dst_fmt);
    const int src_components = sd->nb_components / src_planes;
    const int dst_components = dd->nb_components / dst_planes;
    AVFrame *src = alloc_frame(src_fmt);
    AVFrame *dst = alloc_frame(dst_fmt);
    struct SwsContext *sws = NULL;
    unsigned long checksum = 1;
    int ret = AVERROR(ENOMEM);

    if (!src || !dst)
        goto end;
    /* Exercise every half-float bit pattern in every plane, with different
     * plane offsets to detect swapped channels. WIDTH also tests row padding. */
    for (int p = 0; p < src_planes; p++) {
        for (int y = 0; y < HEIGHT; y++) {
            for (int x = 0; x < WIDTH * src_components; x++) {
                uint8_t *s = src->data[p] + y * src->linesize[p] + 2 * x;
                uint16_t h = y * WIDTH + x + p * 103;
                if (sd->flags & AV_PIX_FMT_FLAG_BE)
                    AV_WB16(s, h);
                else
                    AV_WL16(s, h);
            }
        }
    }

    if (mode >= 4) {
        sws = sws_alloc_context();
        if (!sws)
            goto end;
        av_opt_set_int(sws, "threads", mode == 4 ? 1 : 4, 0);
        ret = sws_scale_frame(sws, dst, src);
        if (ret < 0)
            goto end;
    } else {
        sws = sws_getContext(WIDTH, HEIGHT, src_fmt, WIDTH, HEIGHT, dst_fmt,
                             SWS_BILINEAR, NULL, NULL, NULL);
        if (!sws)
            goto end;
        if (mode == 3) {
            flip_frame(src);
            flip_frame(dst);
        }
        for (int y = 0; y < HEIGHT;) {
            const int h = mode == 0 ? HEIGHT : FFMIN(7, HEIGHT - y);
            const int slice_y = mode == 2 ? HEIGHT - y - h : y;
            const uint8_t *slice[4] = { 0 };
            for (int p = 0; p < src_planes; p++)
                slice[p] = src->data[p] + slice_y * src->linesize[p];
            ret = sws_scale(sws, slice, src->linesize, slice_y, h,
                            dst->data, dst->linesize);
            if (ret < 0)
                goto end;
            y += h;
        }
        if (mode == 3) {
            flip_frame(src);
            flip_frame(dst);
        }
    }

    for (int p = 0; p < dst_planes; p++) {
        for (int y = 0; y < HEIGHT; y++) {
            for (int x = 0; x < WIDTH * dst_components; x++) {
                const uint8_t *d = dst->data[p] + y * dst->linesize[p] + 4 * x;
                uint32_t f = dd->flags & AV_PIX_FMT_FLAG_BE ? AV_RB32(d) : AV_RL32(d);
                uint8_t bytes[4];
                /* Hardware and table conversions may quiet NaNs differently.
                 * Normalize their payload and sign for a portable reference. */
                if ((f & 0x7fffffff) > 0x7f800000)
                    f = 0x7fc00000;
                AV_WL32(bytes, f);
                checksum = av_adler32_update(checksum, bytes, sizeof(bytes));
            }
        }
    }
    printf(" %08lx", checksum);
    ret = 0;
end:
    sws_freeContext(sws);
    av_frame_free(&src);
    av_frame_free(&dst);
    return ret;
}

int main(void)
{
    static const enum AVPixelFormat inputs[] = {
        AV_PIX_FMT_GBRPF16LE, AV_PIX_FMT_GBRPF16BE,
        AV_PIX_FMT_GBRAPF16LE, AV_PIX_FMT_GBRAPF16BE,
    };
    static const enum AVPixelFormat outputs[] = {
        AV_PIX_FMT_GBRPF32LE, AV_PIX_FMT_GBRPF32BE,
        AV_PIX_FMT_GBRAPF32LE, AV_PIX_FMT_GBRAPF32BE,
    };

    for (int i = 0; i < FF_ARRAY_ELEMS(inputs); i++) {
        for (int j = 0; j < FF_ARRAY_ELEMS(outputs); j++) {
            printf("%s -> %s:", av_get_pix_fmt_name(inputs[i]),
                   av_get_pix_fmt_name(outputs[j]));
            /* Whole image, top-down slices, bottom-up slices, negative strides,
             * and the frame API with one and four threads, respectively. */
            for (int mode = 0; mode < 6; mode++)
                if (test(inputs[i], outputs[j], mode) < 0)
                    return 1;
            printf("\n");
        }
    }
    static const enum AVPixelFormat gray_inputs[] = {
        AV_PIX_FMT_GRAYF16LE, AV_PIX_FMT_GRAYF16BE,
        AV_PIX_FMT_YAF16LE, AV_PIX_FMT_YAF16BE,
    };
    static const enum AVPixelFormat gray_outputs[] = {
        AV_PIX_FMT_GRAYF32LE, AV_PIX_FMT_GRAYF32BE,
        AV_PIX_FMT_YAF32LE, AV_PIX_FMT_YAF32BE,
    };
    for (int i = 0; i < FF_ARRAY_ELEMS(gray_inputs); i++) {
        for (int j = 0; j < FF_ARRAY_ELEMS(gray_outputs); j++) {
            /* Match grayscale layouts, with or without interleaved alpha. */
            if (i / 2 != j / 2)
                continue;
            printf("%s -> %s:", av_get_pix_fmt_name(gray_inputs[i]),
                   av_get_pix_fmt_name(gray_outputs[j]));
            for (int mode = 0; mode < 6; mode++)
                if (test(gray_inputs[i], gray_outputs[j], mode) < 0)
                    return 1;
            printf("\n");
        }
    }
    return 0;
}
