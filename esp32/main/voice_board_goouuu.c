// SPDX-License-Identifier: Apache-2.0
// GOOUUU N16R8 header map: https://github.com/profharris/GOOUUU_ESP32-S3-CAM
// External wiring in devices/goouuu-esp32-s3-cam.md. L/R low selects the left slot.
#include "voice_board.h"
#include "driver/i2s_std.h"
#include "esp_check.h"
#include "esp_log.h"
#include <stdatomic.h>
#include <string.h>
#include <stdlib.h>

static i2s_chan_handle_t tx, rx;
static atomic_int volume;

enum { DMA_FRAMES = 240 };
#if CONFIG_MUSE_VOICE_SOFTWARE_AEC
#include "freertos/FreeRTOS.h"
#include "esp_attr.h"

// Capture TX after gain and buffering, before auto-clear. TX and RX share a
// clock. One descriptor = 5 ms. Track the RX timeline across scheduler jitter.
enum { REF_BLOCK = DMA_FRAMES / 3, REF_BLOCKS = 16, BLOCKS_PER_READ = 4 };
_Static_assert(VOICE_SPEAKER_RATE == VOICE_MIC_RATE * 3 && VOICE_MIC_RATE == 16000,
               "GOOUUU playback reference expects 48 kHz TX and 16 kHz capture");
static DRAM_ATTR int16_t played[REF_BLOCKS][REF_BLOCK];
static portMUX_TYPE ref_lock = portMUX_INITIALIZER_UNLOCKED;
static unsigned completed, next_ref;
static bool synced;

static bool IRAM_ATTR tap_playout(i2s_chan_handle_t channel, i2s_event_data_t *event, void *ctx)
{
    const int32_t *stereo = event->dma_buf;
    if (!stereo || event->size != DMA_FRAMES * 2 * sizeof(int32_t)) return false;
    portENTER_CRITICAL_ISR(&ref_lock);
    int16_t *dst = played[completed % REF_BLOCKS];
    for (unsigned i = 0; i < REF_BLOCK; ++i) {
        // Last of each three interpolated frames is the original mono sample.
        dst[i] = stereo[6 * i + 4] >> 16;
    }
    ++completed;
    portEXIT_CRITICAL_ISR(&ref_lock);
    return false;
}

bool voice_board_played_reference(int16_t *pcm, size_t frames)
{
    if (frames != REF_BLOCK * BLOCKS_PER_READ) return false;
    portENTER_CRITICAL(&ref_lock);
    // Start one descriptor early so the filter sees playback before its echo.
    if (!synced) {
        next_ref = completed > BLOCKS_PER_READ + 1 ? completed - BLOCKS_PER_READ - 1 : 0;
        synced = true;
    }
    unsigned available = completed - next_ref;
    if (available > REF_BLOCKS) {
        // The mic can keep running while the player is idle. If TX later
        // resumes after a long gap, discard stale history and use the newest
        // blocks still in the ring.
        next_ref = completed - BLOCKS_PER_READ;
        available = BLOCKS_PER_READ;
    }
    unsigned copy_blocks = available < BLOCKS_PER_READ ? available : BLOCKS_PER_READ;
    for (unsigned i = 0; i < copy_blocks; ++i) {
        memcpy(pcm + i * REF_BLOCK, played[next_ref % REF_BLOCKS], sizeof(played[0]));
        ++next_ref;
    }
    if (copy_blocks < BLOCKS_PER_READ) {
        // No TX callback means the amp is idle. That is a valid zero-valued
        // echo reference, not a reason to abandon AEC for the rest of the call.
        memset(pcm + copy_blocks * REF_BLOCK, 0,
               (BLOCKS_PER_READ - copy_blocks) * REF_BLOCK * sizeof(*pcm));
    }
    portEXIT_CRITICAL(&ref_lock);
    return true;
}
#endif
// Only the player task writes these counters. Count frames accepted by TX,
// separately from the decoded samples reported by the chat task.
static size_t tx_frames, tx_errors;
static int32_t tx_peak;
static int32_t history[3][3];
static unsigned pos;
// First-order 80 Hz high-pass at 16 kHz, after decimation. This removes DC
// and handling/speaker rumble without touching the I2S echo reference.
static int32_t hp_prev_input, hp_prev_output;
enum { HP_ALPHA_Q15 = 31769 };

esp_err_t voice_board_init(void)
{
    i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan.auto_clear_after_cb = true;
    chan.dma_frame_num = DMA_FRAMES;
    chan.dma_desc_num = 8;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan, &tx, &rx), "goouuu", "duplex I2S");
    const i2s_std_config_t cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(VOICE_SPEAKER_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = { .mclk = I2S_GPIO_UNUSED, .bclk = 1, .ws = 2, .din = 21, .dout = 47 },
    };
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(tx, &cfg), "goouuu", "TX");
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(rx, &cfg), "goouuu", "RX");
#if CONFIG_MUSE_VOICE_SOFTWARE_AEC
    const i2s_event_callbacks_t callbacks = { .on_sent = tap_playout };
    ESP_RETURN_ON_ERROR(i2s_channel_register_event_callback(tx, &callbacks, NULL), "goouuu", "TX reference");
#endif
    return i2s_channel_enable(tx);
}

esp_err_t voice_board_mic_start(void)
{
#if CONFIG_MUSE_VOICE_SOFTWARE_AEC
    portENTER_CRITICAL(&ref_lock);
    completed = next_ref = 0;
    synced = false;
    portEXIT_CRITICAL(&ref_lock);
#endif
    memset(history, 0, sizeof(history));
    pos = 0;
    hp_prev_input = hp_prev_output = 0;
    return i2s_channel_enable(rx);
}

void voice_board_mic_stop(void) { i2s_channel_disable(rx); }

// Three cascaded moving averages suppress aliasing before 3:1 decimation.
// Ignore the mic's floating low byte and apply 18 dB gain before saturation.
size_t voice_board_mic_read(int16_t *pcm, size_t frames, int *peak)
{
    int32_t raw[96][2];
    *peak = 0;
    size_t done = 0;
    while (done < frames) {
        size_t n = frames - done > 32 ? 32 : frames - done;
        size_t bytes = 0;
        size_t need = n * 3 * sizeof(raw[0]);
        if (i2s_channel_read(rx, raw, need, &bytes, 500) != ESP_OK || bytes != need) return 0;
        for (size_t i = 0; i < 3 * n; ++i) {
            int32_t x = raw[i][0] >> 8;
            for (int k = 0; k < 3; ++k) {
                history[k][pos] = x;
                x = history[k][0] + history[k][1] + history[k][2];
            }
            pos = (pos + 1) % 3;
            if (pos) continue;
            x /= 27 * 32;
            int32_t filtered = x - hp_prev_input +
                               (int32_t)(((int64_t)HP_ALPHA_Q15 * hp_prev_output) >> 15);
            hp_prev_input = x;
            hp_prev_output = filtered;
            x = filtered;
            if (x > INT16_MAX) x = INT16_MAX;
            if (x < INT16_MIN) x = INT16_MIN;
            pcm[done++] = x;
            if (abs(x) > *peak) *peak = abs(x);
        }
    }
    return done;
}

esp_err_t voice_board_speaker_write(const int32_t *frames, size_t count)
{
    int32_t out[64][2];
    int gain = atomic_load(&volume);
    while (count) {
        size_t n = count > 64 ? 64 : count;
        for (size_t i = 0; i < n; ++i) {
            int64_t sum = (int64_t)frames[2*i] + frames[2*i+1];
            out[i][0] = out[i][1] = sum * gain / 200;
            int32_t sample = out[i][0] >> 16;
            if (abs(sample) > tx_peak) tx_peak = abs(sample);
        }
        size_t bytes = 0;
        size_t need = n * sizeof(out[0]);
        esp_err_t err = i2s_channel_write(tx, out, need, &bytes, 500);
        tx_frames += bytes / sizeof(out[0]);
        if (err != ESP_OK || bytes != need) {
            if (err == ESP_OK) err = ESP_ERR_TIMEOUT;
            if (tx_errors++ == 0) {
                ESP_LOGE("goouuu", "I2S TX: %s (%zu/%zu bytes)", esp_err_to_name(err), bytes, need);
            }
            return err;
        }
        count -= n;
        frames += 2 * n;
    }
    return ESP_OK;
}

void voice_board_set_volume(int percent) { atomic_store(&volume, percent); }
// The breakout enables the amp in hardware. Report one summary per reply.
void voice_board_amp(bool on)
{
    if (on) {
        tx_frames = tx_errors = 0;
        tx_peak = 0;
    } else {
        ESP_LOGI("goouuu", "I2S TX: frames=%zu peak=%d/32768 volume=%d errors=%zu",
                 tx_frames, (int)tx_peak, atomic_load(&volume), tx_errors);
    }
}
bool voice_board_muted(void) { return false; }
bool voice_board_echo_cancelled(void) { return false; }
int voice_board_dial_steps(void) { return 0; }
