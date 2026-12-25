/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "muse_aec.h"

#include <stdbool.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_aec.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "muse_audio.h"

#define AEC_FRAME 512
#define AEC_CAPS (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define REF_CHUNKS CONFIG_MUSE_VOICE_AEC_REF_DELAY_CHUNKS
#define DELAY_RING_SAMPLES 8192
#define DELAY_MAX_SAMPLES 8000 /* 500 ms at 16 kHz */
#if CONFIG_HOMEHUB_VOICE_BOARD_GOOUUU
#define ALIGN_REF_SAMPLES 9600 /* 600 ms, leaves a 100 ms mic window */
#define ALIGN_MIC_SAMPLES 1600
#define ALIGN_FFT_SIZE 8192    /* 600 ms reference + 100 ms mic at 8 kHz */
#endif

#ifndef CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN
#define CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN 0
#endif

_Static_assert(MUSE_AUDIO_RATE == 16000, "AEC expects 16 kHz audio");
_Static_assert(MUSE_AUDIO_CHUNK * 1000 == MUSE_AUDIO_RATE * 20,
               "AEC reference delay is calibrated in 20 ms chunks");
_Static_assert(MUSE_AUDIO_CHUNK <= AEC_FRAME,
               "one call-loop pass must produce at most one AEC frame");

static const char *TAG = "muse_aec";

struct muse_aec {
    aec_handle_t *handle;
    int16_t *mic_frame;
    int16_t *ref_frame;
    int16_t *out_frame;
    int16_t *ref_chunk;
    int16_t *delay_line;
    unsigned delay_samples;
    unsigned delay_pos;
    size_t used;
#if CONFIG_HOMEHUB_VOICE_BOARD_GOOUUU && CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN
    int16_t *ref_history;
    int16_t *mic_history;
    float *ref_fft;
    float *mic_fft;
    float *twiddle;
    size_t ref_head, ref_count;
    size_t mic_head, mic_count;
    unsigned estimate_chunks;
    bool delay_seeded;
    float last_residual_rms;
    int64_t last_delay_log_us;
#endif
};

void muse_aec_stop(muse_aec_t *a)
{
    if (!a) return;
    if (a->handle) aec_destroy(a->handle);
    free(a->mic_frame);
    free(a->ref_frame);
    free(a->out_frame);
    free(a->ref_chunk);
    free(a->delay_line);
#if CONFIG_HOMEHUB_VOICE_BOARD_GOOUUU && CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN
    free(a->ref_history);
    free(a->mic_history);
    free(a->ref_fft);
    free(a->mic_fft);
    free(a->twiddle);
#endif
    free(a);
}

#if CONFIG_HOMEHUB_VOICE_BOARD_GOOUUU && CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN
static void align_fft(float *data, const float *twiddle, bool inverse)
{
    unsigned j = 0;
    for (unsigned i = 1; i < ALIGN_FFT_SIZE; ++i) {
        unsigned bit = ALIGN_FFT_SIZE >> 1;
        while (j & bit) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if (i < j) {
            float re = data[2 * i], im = data[2 * i + 1];
            data[2 * i] = data[2 * j];
            data[2 * i + 1] = data[2 * j + 1];
            data[2 * j] = re;
            data[2 * j + 1] = im;
        }
    }
    for (unsigned len = 2; len <= ALIGN_FFT_SIZE; len <<= 1) {
        unsigned half = len >> 1;
        unsigned step = ALIGN_FFT_SIZE / len;
        for (unsigned base = 0; base < ALIGN_FFT_SIZE; base += len) {
            for (unsigned k = 0; k < half; ++k) {
                unsigned wi = 2 * k * step;
                float wr = twiddle[wi];
                float wi_im = twiddle[wi + 1] * (inverse ? -1.0f : 1.0f);
                unsigned even = base + k, odd = even + half;
                float or = data[2 * odd], oi = data[2 * odd + 1];
                float tr = wr * or - wi_im * oi;
                float ti = wr * oi + wi_im * or;
                float er = data[2 * even], ei = data[2 * even + 1];
                data[2 * even] = er + tr;
                data[2 * even + 1] = ei + ti;
                data[2 * odd] = er - tr;
                data[2 * odd + 1] = ei - ti;
            }
        }
    }
    if (inverse) {
        const float scale = 1.0f / (float)ALIGN_FFT_SIZE;
        for (unsigned i = 0; i < ALIGN_FFT_SIZE; ++i) {
            data[2 * i] *= scale;
            data[2 * i + 1] *= -scale;
        }
    }
}

/* GCC-PHAT on 8 kHz copies of the latest 600 ms playback and 100 ms mic.
 * The PHAT spectrum removes room/speaker coloration; confidence rejects weak
 * peaks and double-talk instead of moving the AEC to a guessed delay. */
static bool align_estimate(muse_aec_t *a, unsigned *delay_samples,
                           float *peak_score, float *peak_ratio)
{
    size_t ref_n = a->ref_count / 2;
    size_t mic_n = a->mic_count / 2;
    if (mic_n < ALIGN_MIC_SAMPLES / 2 || ref_n <= mic_n + 80) return false;
    if (ref_n > ALIGN_REF_SAMPLES / 2) ref_n = ALIGN_REF_SAMPLES / 2;
    size_t max_lag = ref_n - mic_n;
    if (max_lag > DELAY_MAX_SAMPLES / 2) max_lag = DELAY_MAX_SAMPLES / 2;

    size_t ref_start = (a->ref_head + ALIGN_REF_SAMPLES - a->ref_count) % ALIGN_REF_SAMPLES;
    size_t mic_start = (a->mic_head + ALIGN_MIC_SAMPLES - a->mic_count) % ALIGN_MIC_SAMPLES;
    float ref_mean = 0, mic_mean = 0;
    for (size_t i = 0; i < ref_n; ++i) {
        size_t at = (ref_start + i * 2) % ALIGN_REF_SAMPLES;
        ref_mean += ((float)a->ref_history[at] + a->ref_history[(at + 1) % ALIGN_REF_SAMPLES]) * 0.5f;
    }
    for (size_t i = 0; i < mic_n; ++i) {
        size_t at = (mic_start + i * 2) % ALIGN_MIC_SAMPLES;
        mic_mean += ((float)a->mic_history[at] + a->mic_history[(at + 1) % ALIGN_MIC_SAMPLES]) * 0.5f;
    }
    ref_mean /= (float)ref_n;
    mic_mean /= (float)mic_n;
    memset(a->ref_fft, 0, 2 * ALIGN_FFT_SIZE * sizeof(float));
    memset(a->mic_fft, 0, 2 * ALIGN_FFT_SIZE * sizeof(float));
    int64_t ref_energy = 0;
    size_t rms_start = (ref_start + (ref_n > ALIGN_MIC_SAMPLES / 2 ? (ref_n - ALIGN_MIC_SAMPLES / 2) * 2 : 0)) % ALIGN_REF_SAMPLES;
    for (size_t i = 0; i < ref_n; ++i) {
        size_t at = (ref_start + i * 2) % ALIGN_REF_SAMPLES;
        float v = (((float)a->ref_history[at] + a->ref_history[(at + 1) % ALIGN_REF_SAMPLES]) * 0.5f - ref_mean) / 32768.0f;
        a->ref_fft[2 * i] = v;
        if (i >= ref_n - (ALIGN_MIC_SAMPLES / 2)) {
            size_t rms_at = (rms_start + (i - (ref_n - ALIGN_MIC_SAMPLES / 2)) * 2) % ALIGN_REF_SAMPLES;
            int32_t sample = ((int32_t)a->ref_history[rms_at] + a->ref_history[(rms_at + 1) % ALIGN_REF_SAMPLES]) / 2;
            ref_energy += (int64_t)sample * sample;
        }
    }
    if (ref_energy < (int64_t)(ALIGN_MIC_SAMPLES / 2) * 80 * 80) return false;
    for (size_t i = 0; i < mic_n; ++i) {
        size_t at = (mic_start + i * 2) % ALIGN_MIC_SAMPLES;
        float v = (((float)a->mic_history[at] + a->mic_history[(at + 1) % ALIGN_MIC_SAMPLES]) * 0.5f - mic_mean) / 32768.0f;
        a->mic_fft[2 * i] = v;
    }

    align_fft(a->ref_fft, a->twiddle, false);
    align_fft(a->mic_fft, a->twiddle, false);
    for (size_t k = 0; k < ALIGN_FFT_SIZE; ++k) {
        float xr = a->ref_fft[2 * k], xi = a->ref_fft[2 * k + 1];
        float yr = a->mic_fft[2 * k], yi = a->mic_fft[2 * k + 1];
        float re = xr * yr + xi * yi;
        float im = xi * yr - xr * yi;
        float mag = sqrtf(re * re + im * im);
        if (mag > 1.0e-9f) {
            a->ref_fft[2 * k] = re / mag;
            a->ref_fft[2 * k + 1] = im / mag;
        } else {
            a->ref_fft[2 * k] = a->ref_fft[2 * k + 1] = 0;
        }
    }
    align_fft(a->ref_fft, a->twiddle, true);

    size_t best_lag = 0;
    float best = 0;
    for (size_t lag = 0; lag <= max_lag; ++lag) {
        float value = fabsf(a->ref_fft[2 * lag]);
        if (value > best) {
            best = value;
            best_lag = lag;
        }
    }
    float runner = 0, mean = 0;
    size_t count = 0;
    for (size_t lag = 0; lag <= max_lag; ++lag) {
        float value = fabsf(a->ref_fft[2 * lag]);
        if (lag + 24 >= best_lag && lag <= best_lag + 24) continue;
        if (value > runner) runner = value;
        mean += value;
        ++count;
    }
    if (!count) return false;
    mean /= (float)count;
    float ratio = best / (runner + 1.0e-6f);
    float floor_ratio = best / (mean + 1.0e-6f);
    *peak_score = best;
    *peak_ratio = ratio;
    // The old 1.25 runner-up ratio accepted weak peaks that jumped between
    // unrelated lags in live calls. Keep the previous delay until the peak is
    // both prominent over its runner-up and separated from the noise floor.
    if (best < 0.05f || ratio < 1.8f || floor_ratio < 4.5f) return false;
    /* A loud uncorrelated residual is double-talk. A clear reference peak
     * still wins, which lets the tracker recover from a misaligned AEC. */
    if (a->last_residual_rms > CONFIG_MUSE_VOICE_AEC_BARGE_RMS && ratio < 2.2f) return false;
    *delay_samples = (unsigned)((max_lag - best_lag) * 2);
    if (*delay_samples > DELAY_MAX_SAMPLES) *delay_samples = DELAY_MAX_SAMPLES;
    return true;
}

static void align_update(muse_aec_t *a)
{
    unsigned candidate = 0;
    float peak = 0, ratio = 0;
    if (!align_estimate(a, &candidate, &peak, &ratio)) {
        ESP_LOGD(TAG, "auto delay hold: weak peak or double-talk");
        return;
    }
    int difference = (int)candidate - (int)a->delay_samples;
    bool desync = a->delay_seeded && abs(difference) >= 640;
    if (!a->delay_seeded || desync) {
        a->delay_samples = candidate;
        a->delay_seeded = true;
        ESP_LOGW(TAG, "reference %s: %u ms (GCC-PHAT %.3f, peak ratio %.2f)",
                 desync ? "desync realigned" : "calibrated", candidate * 1000 / MUSE_AUDIO_RATE, peak, ratio);
        return;
    }
    if (difference > 2) difference = 2;
    if (difference < -2) difference = -2;
    a->delay_samples = (unsigned)((int)a->delay_samples + difference);
    int64_t now = esp_timer_get_time();
    if (now - a->last_delay_log_us >= 1000000) {
        ESP_LOGI(TAG, "reference delay %u ms (GCC-PHAT %.3f, peak ratio %.2f)",
                 a->delay_samples * 1000 / MUSE_AUDIO_RATE, peak, ratio);
        a->last_delay_log_us = now;
    }
}
#endif

muse_aec_t *muse_aec_start(void)
{
    muse_aec_t *a = heap_caps_calloc(1, sizeof(*a), AEC_CAPS);
    if (!a) return NULL;
    aec_config_t cfg = {
        .mic_num = 1, .ref_num = 1, .out_num = 1,
        .filter_length = 4, .sample_rate = MUSE_AUDIO_RATE,
        .caps = AEC_CAPS, .mode = AEC_MODE_FD_HIGH_PERF,
        .nlp_level = AEC_NLP_LEVEL_NORMAL,
    };
    a->handle = aec_create_from_config(&cfg);
    /* The 20 ms call loop produces at most one 512-sample AEC frame per pass.
     * If the library changes frame size, fail closed to the half-duplex path. */
    if (!a->handle || aec_get_chunksize(a->handle) != AEC_FRAME) goto fail;
    a->mic_frame = heap_caps_aligned_alloc(16, AEC_FRAME * sizeof(int16_t), AEC_CAPS);
    a->ref_frame = heap_caps_aligned_alloc(16, AEC_FRAME * sizeof(int16_t), AEC_CAPS);
    a->out_frame = heap_caps_aligned_alloc(16, AEC_FRAME * sizeof(int16_t), AEC_CAPS);
    a->ref_chunk = heap_caps_aligned_alloc(16, MUSE_AUDIO_CHUNK * sizeof(int16_t), AEC_CAPS);
    a->delay_line = heap_caps_calloc(DELAY_RING_SAMPLES, sizeof(int16_t), AEC_CAPS);
    a->delay_samples = REF_CHUNKS * MUSE_AUDIO_CHUNK;
    if (!a->mic_frame || !a->ref_frame || !a->out_frame || !a->ref_chunk || !a->delay_line) goto fail;
#if CONFIG_HOMEHUB_VOICE_BOARD_GOOUUU && CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN
    a->ref_history = heap_caps_calloc(ALIGN_REF_SAMPLES, sizeof(int16_t), AEC_CAPS);
    a->mic_history = heap_caps_calloc(ALIGN_MIC_SAMPLES, sizeof(int16_t), AEC_CAPS);
    a->ref_fft = heap_caps_aligned_alloc(16, 2 * ALIGN_FFT_SIZE * sizeof(float), AEC_CAPS);
    a->mic_fft = heap_caps_aligned_alloc(16, 2 * ALIGN_FFT_SIZE * sizeof(float), AEC_CAPS);
    a->twiddle = heap_caps_aligned_alloc(16, ALIGN_FFT_SIZE * sizeof(float), AEC_CAPS);
    if (!a->ref_history || !a->mic_history || !a->ref_fft || !a->mic_fft || !a->twiddle) goto fail;
    for (unsigned k = 0; k < ALIGN_FFT_SIZE / 2; ++k) {
        float phase = -6.28318530718f * (float)k / (float)ALIGN_FFT_SIZE;
        a->twiddle[2 * k] = cosf(phase);
        a->twiddle[2 * k + 1] = sinf(phase);
    }
#endif
    ESP_LOGI(TAG, "software AEC ready: initial reference delay %u ms%s",
             a->delay_samples * 1000 / MUSE_AUDIO_RATE,
#if CONFIG_HOMEHUB_VOICE_BOARD_GOOUUU && CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN
             ", auto alignment enabled"
#else
             ""
#endif
    );
    return a;
fail:
    ESP_LOGW(TAG, "software AEC unavailable; using half-duplex call audio");
    muse_aec_stop(a);
    return NULL;
}

int16_t *muse_aec_output(muse_aec_t *a)
{
    return a ? a->out_frame : NULL;
}

unsigned muse_aec_delay_ms(const muse_aec_t *a)
{
    return a ? a->delay_samples * 1000 / MUSE_AUDIO_RATE : 0;
}

void muse_aec_seed_delay(muse_aec_t *a, unsigned delay_ms)
{
    if (!a) return;
    unsigned samples = delay_ms * MUSE_AUDIO_RATE / 1000;
    if (samples > DELAY_MAX_SAMPLES) samples = DELAY_MAX_SAMPLES;
    a->delay_samples = samples;
#if CONFIG_HOMEHUB_VOICE_BOARD_GOOUUU && CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN
    a->delay_seeded = true;
#endif
}

bool muse_aec_alignment_ready(const muse_aec_t *a)
{
#if CONFIG_HOMEHUB_VOICE_BOARD_GOOUUU && CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN
    return a && a->delay_seeded;
#else
    return a != NULL;
#endif
}

size_t muse_aec_feed(muse_aec_t *a, const int16_t *mic,
                     const int16_t *played, size_t played_frames)
{
    if (!a || !mic || !played) return 0;
    if (played_frames != MUSE_AUDIO_CHUNK) return 0;
#if CONFIG_HOMEHUB_VOICE_BOARD_GOOUUU && CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN
    for (size_t i = 0; i < played_frames; ++i) {
        a->ref_history[a->ref_head] = played[i];
        a->ref_head = (a->ref_head + 1) % ALIGN_REF_SAMPLES;
        if (a->ref_count < ALIGN_REF_SAMPLES) ++a->ref_count;
        a->mic_history[a->mic_head] = mic[i];
        a->mic_head = (a->mic_head + 1) % ALIGN_MIC_SAMPLES;
        if (a->mic_count < ALIGN_MIC_SAMPLES) ++a->mic_count;
    }
#endif
    for (size_t i = 0; i < played_frames; ++i) {
        a->delay_line[a->delay_pos] = played[i];
        if (a->delay_samples) {
            unsigned read = (a->delay_pos + DELAY_RING_SAMPLES - a->delay_samples) % DELAY_RING_SAMPLES;
            a->ref_chunk[i] = a->delay_line[read];
        } else {
            a->ref_chunk[i] = played[i];
        }
        a->delay_pos = (a->delay_pos + 1) % DELAY_RING_SAMPLES;
    }
    size_t offset = 0;
    size_t result = 0;
    while (offset < MUSE_AUDIO_CHUNK) {
        size_t take = AEC_FRAME - a->used;
        if (take > MUSE_AUDIO_CHUNK - offset) take = MUSE_AUDIO_CHUNK - offset;
        memcpy(a->mic_frame + a->used, mic + offset, take * sizeof(int16_t));
        memcpy(a->ref_frame + a->used, a->ref_chunk + offset, take * sizeof(int16_t));
        a->used += take;
        offset += take;
        if (a->used == AEC_FRAME) {
            aec_process(a->handle, a->mic_frame, a->ref_frame, a->out_frame);
            a->used = 0;
            result = AEC_FRAME;
            int64_t energy = 0;
            for (size_t i = 0; i < AEC_FRAME; ++i) energy += (int32_t)a->out_frame[i] * a->out_frame[i];
            a->last_residual_rms = sqrtf((float)energy / AEC_FRAME);
        }
    }
#if CONFIG_HOMEHUB_VOICE_BOARD_GOOUUU && CONFIG_MUSE_VOICE_AEC_AUTO_ALIGN
    if (++a->estimate_chunks >= 5) {
        a->estimate_chunks = 0;
        align_update(a);
    }
#endif
    return result;
}
