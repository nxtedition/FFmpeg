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

#include <string.h>

#include "libavutil/avassert.h"
#include "libavutil/common.h"
#include "libavutil/slicethread.h"

typedef struct TestContext {
    int jobs[13], limit, main_calls, fail;
} TestContext;

static int worker(void *opaque, int job, int thread, int jobs, int threads)
{
    TestContext *test = opaque;

    av_assert0(jobs == FF_ARRAY_ELEMS(test->jobs) && job >= 0 && job < jobs);
    av_assert0(threads == test->limit && thread >= 0 && thread < threads);
    test->jobs[job]++;
    return !job && test->fail ? -1 : 0;
}

static int main_cb(void *opaque)
{
    TestContext *test = opaque;
    test->main_calls++;
    return 0;
}

int main(void)
{
    const int limits[] = { 1, 3, 2, 0, 8, 1 };
    TestContext test = { 0 };

    for (int main = 0; main < 2; main++) {
        AVSliceThread *ctx;
        if (avpriv_slicethread_create2(&ctx, &test, worker, main ? main_cb : NULL, 4) != 4)
            return 1;
        for (int i = 0; i < FF_ARRAY_ELEMS(limits); i++) {
            test.limit = limits[i] ? FFMIN(limits[i], 4) : 4;
            for (int use_main = 0; use_main < 2; use_main++) {
                memset(test.jobs, 0, sizeof(test.jobs));
                test.main_calls = 0;
                test.fail = 0;
                av_assert0(!avpriv_slicethread_execute_with_limit(ctx, FF_ARRAY_ELEMS(test.jobs),
                                                                  use_main, limits[i]));
                for (int j = 0; j < FF_ARRAY_ELEMS(test.jobs); j++)
                    av_assert0(test.jobs[j] == 1);
                av_assert0(test.main_calls == (main && use_main));
                test.fail = 1;
                av_assert0(avpriv_slicethread_execute_with_limit(ctx, FF_ARRAY_ELEMS(test.jobs),
                                                                 use_main, limits[i]) == -1);
            }
        }
        avpriv_slicethread_free(&ctx);
    }
    return 0;
}
