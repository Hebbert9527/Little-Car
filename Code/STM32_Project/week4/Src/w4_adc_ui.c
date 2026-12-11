/* ============================================================================
 * w4_adc_ui.c — Minimal ADC1 Single-Shot Potentiometer Demo Speed Adjuster
 *
 * Pin: PA0 (NUCLEO CN8-1 / Arduino A0 / ADC1_IN0), powered by 3.3 V + GND.
 *
 * Safety & coexistence guarantees:
 *   1. Never drives PWM or queues motion commands; only adjusts w4_cruise_request.
 *   2. Locked out completely whenever the car is PLANNING, TRACKING, stopping,
 *      or resetting, so motor PWM EMI or accidental knob touches during real
 *      runs cannot affect driving or conflict with Bluetooth SPEED commands.
 *   3. Re-anchors baseline at boot, after every run, and whenever Bluetooth
 *      changes w4_cruise_request, so untouched knobs never overwrite Bluetooth.
 *   4. Uses single-shot polling (~22 us / 50 ms) with bounded 2 ms timeout:
 *      no DMA2 channel used, zero ISR overhead, zero LiDAR DMA interference.
 * ==========================================================================*/

#include "w4_adc_ui.h"
#include <stddef.h>

#if W4_ENABLE_ADC_UI

#include "w4_contract.h"
#include "w4_nav.h"
#include "stm32f4xx_hal.h"
#include <math.h>
#include <stdio.h>

#define ADC_UI_CMD_ID_BASE       100000U
#define ADC_UI_POT_WARMUP_POLLS  4U      /* 200 ms baseline settle */
#define ADC_UI_POT_ACK_PERIOD_MS 200U    /* Rate-limit SPEED ACK frames */
#define ADC_UI_RAW_TX_PERIOD_MS  1000U   /* Optional 1 Hz raw diag */

static ADC_HandleTypeDef s_adc1;
static bool s_ready;
static bool s_locked_moving;

static uint8_t s_warmup;
static float s_pot_ema;
static float s_pot_anchor;
static float s_last_seen_cruise;
static float s_last_speed_mps;
static uint16_t s_last_raw;

static uint32_t s_local_cmd_seq;
static uint32_t s_last_ack_ms;
static bool s_ack_pending;
#if W4_ADC_UI_ENABLE_RAW_DIAG
static uint32_t s_last_raw_tx_ms;
#endif

static uint32_t next_local_cmd_id(void)
{
    ++s_local_cmd_seq;
    return ADC_UI_CMD_ID_BASE + s_local_cmd_seq;
}

static bool sample_pot_raw(uint16_t *out_raw)
{
    if (HAL_ADC_Start(&s_adc1) != HAL_OK) {
        return false;
    }
    if (HAL_ADC_PollForConversion(&s_adc1, 2U) != HAL_OK) {
        (void)HAL_ADC_Stop(&s_adc1);
        return false;
    }
    uint32_t val = HAL_ADC_GetValue(&s_adc1);
    (void)HAL_ADC_Stop(&s_adc1);
    if (val > 4095U) {
        val = 4095U;
    }
    *out_raw = (uint16_t)val;
    return true;
}

static float raw_to_safe_speed(float ema_raw)
{
    float span = (float)(W4_ADC_POT_MAX_RAW - W4_ADC_POT_MIN_RAW);
    if (span < 1.0f) {
        span = 1.0f;
    }
    float norm = (ema_raw - (float)W4_ADC_POT_MIN_RAW) / span;
    if (norm < 0.0f) {
        norm = 0.0f;
    } else if (norm > 1.0f) {
        norm = 1.0f;
    }

    float min_v = W4_ADC_POT_MIN_SPEED_MPS;
    float max_v = w4_config.max_v;
    if (!isfinite(max_v) || max_v > W4_ADC_POT_MAX_SPEED_MPS) {
        max_v = W4_ADC_POT_MAX_SPEED_MPS;
    }
    if (max_v < min_v) {
        max_v = min_v;
    }

    /* Quantize to 0.01 m/s steps to match PC monitor slider & protocol. */
    float speed = min_v + norm * (max_v - min_v);
    speed = floorf(speed * 100.0f + 0.5f) * 0.01f;
    if (!isfinite(speed) || speed < min_v) {
        speed = min_v;
    } else if (speed > max_v) {
        speed = max_v;
    }
    return speed;
}

bool W4AdcUi_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    ADC_ChannelConfTypeDef ch = {0};

    s_ready = false;
    s_locked_moving = false;
    s_warmup = 0U;
    s_pot_ema = 0.0f;
    s_pot_anchor = 0.0f;
    s_last_seen_cruise = 0.0f;
    s_last_speed_mps = 0.0f;
    s_last_raw = 0U;
    s_ack_pending = false;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    gpio.Pin = W4_ADC_UI_POT_PIN;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(W4_ADC_UI_GPIO_PORT, &gpio);

    /* Single-shot software-triggered conversion at PCLK2/4 = 22.5 MHz (<=36 MHz). */
    s_adc1.Instance = ADC1;
    s_adc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    s_adc1.Init.Resolution = ADC_RESOLUTION_12B;
    s_adc1.Init.ScanConvMode = DISABLE;
    s_adc1.Init.ContinuousConvMode = DISABLE;
    s_adc1.Init.DiscontinuousConvMode = DISABLE;
    s_adc1.Init.NbrOfDiscConversion = 0U;
    s_adc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    s_adc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    s_adc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    s_adc1.Init.NbrOfConversion = 1U;
    s_adc1.Init.DMAContinuousRequests = DISABLE;
    s_adc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    if (HAL_ADC_Init(&s_adc1) != HAL_OK) {
        return false;
    }

    ch.Channel = W4_ADC_UI_POT_CHANNEL;
    ch.Rank = 1U;
    ch.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    ch.Offset = 0U;
    if (HAL_ADC_ConfigChannel(&s_adc1, &ch) != HAL_OK) {
        return false;
    }

    s_ready = true;
    return true;
}

void W4AdcUi_Poll(uint32_t now_ms)
{
    if (!s_ready) {
        return;
    }

    /* Atomic check: lock out ADC completely while moving, planning, or stopping. */
    uint32_t k = W4Port_Lock();
    bool moving = w4_stop_pending || w4_reset_pending ||
                  w4_nav.state == W4_PLANNING || w4_nav.state == W4_TRACKING;
    float cur_cruise = w4_cruise_request;
    W4Port_Unlock(k);

    if (moving) {
        s_locked_moving = true;
        s_warmup = 0U; /* Force clean re-anchor once robot stops again. */
        s_last_seen_cruise = cur_cruise;
        s_ack_pending = false;
        return;
    }
    s_locked_moving = false;

    uint16_t raw = 0U;
    if (!sample_pot_raw(&raw)) {
        return;
    }
    s_last_raw = raw;

    /* Baseline warmup (at boot or immediately after a drive ends). */
    if (s_warmup < ADC_UI_POT_WARMUP_POLLS) {
        if (s_warmup == 0U) {
            s_pot_ema = (float)raw;
        } else {
            s_pot_ema = 0.5f * s_pot_ema + 0.5f * (float)raw;
        }
        ++s_warmup;
        if (s_warmup == ADC_UI_POT_WARMUP_POLLS) {
            s_pot_anchor = s_pot_ema;
            s_last_seen_cruise = cur_cruise;
        }
        return;
    }

    s_pot_ema = 0.8f * s_pot_ema + 0.2f * (float)raw;

    /* If Bluetooth SPEED,v updated w4_cruise_request externally, re-anchor knob
     * immediately so the untouched potentiometer never fights Bluetooth. */
    if (fabsf(cur_cruise - s_last_seen_cruise) > 1e-4f) {
        s_pot_anchor = s_pot_ema;
        s_last_seen_cruise = cur_cruise;
        s_ack_pending = false;
    }

    if (fabsf(s_pot_ema - s_pot_anchor) >= W4_ADC_POT_DEADBAND) {
        s_pot_anchor = s_pot_ema;
        float speed = raw_to_safe_speed(s_pot_ema);

        /* Re-verify still stationary inside lock before committing speed. */
        bool applied = false;
        k = W4Port_Lock();
        if (!w4_stop_pending && !w4_reset_pending &&
            w4_nav.state != W4_PLANNING && w4_nav.state != W4_TRACKING) {
            w4_cruise_request = speed;
            applied = true;
        }
        W4Port_Unlock(k);

        if (applied) {
            s_last_seen_cruise = speed;
            s_last_speed_mps = speed;
            s_ack_pending = true;
        }
    }

    if (s_ack_pending && (uint32_t)(now_ms - s_last_ack_ms) >= ADC_UI_POT_ACK_PERIOD_MS) {
        s_ack_pending = false;
        s_last_ack_ms = now_ms;
        char reason[32];
        snprintf(reason, sizeof reason, "SPEED_MMPS_%ld", lroundf(s_last_speed_mps * 1000.0f));
        W4Ack(next_local_cmd_id(), "OK", reason);
    }

#if W4_ADC_UI_ENABLE_RAW_DIAG
    if ((uint32_t)(now_ms - s_last_raw_tx_ms) >= ADC_UI_RAW_TX_PERIOD_MS) {
        s_last_raw_tx_ms = now_ms;
        char line[80];
        int n = snprintf(line, sizeof line, "D,%lu,ADC_UI,POT,%u,%ld,%ld\n",
                         (unsigned long)now_ms, (unsigned)raw,
                         (long)lroundf(s_pot_ema), (long)lroundf(w4_cruise_request * 1000.0f));
        if (n > 0 && n < (int)sizeof line) {
            (void)W4Telemetry_SubmitLine(line, (uint16_t)n);
        }
    }
#endif
}

bool W4AdcUi_GetSnapshot(W4AdcUiSnapshot *out)
{
    if (out == NULL) {
        return false;
    }
    uint32_t k = W4Port_Lock();
    out->pot_raw = s_last_raw;
    out->speed_mps = s_last_speed_mps;
    out->ready = s_ready;
    out->locked_moving = s_locked_moving;
    W4Port_Unlock(k);
    return s_ready;
}

#else /* W4_ENABLE_ADC_UI == 0 */

bool W4AdcUi_Init(void) { return true; }
void W4AdcUi_Poll(uint32_t now_ms) { (void)now_ms; }
bool W4AdcUi_GetSnapshot(W4AdcUiSnapshot *out)
{
    if (out != NULL) {
        *out = (W4AdcUiSnapshot){0};
    }
    return false;
}

#endif /* W4_ENABLE_ADC_UI */
