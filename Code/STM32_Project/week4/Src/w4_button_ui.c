/* ============================================================================
 * w4_button_ui.c — K1 (Start Round-Trip) & K2 (Immediate Return) GPIO Module
 *
 * Pinout on NUCLEO-F446RE:
 *   - K1: CN10-34 -> PC4 (GPIO input, internal pull-up, active-low to GND)
 *   - K2: CN10-6  -> PC5 (GPIO input, internal pull-up, active-low to GND)
 *
 * Debounce:
 *   - Symmetric 100 ms timestamp software debounce on both press and release.
 *   - One-shot trigger on debounced press edge only (holding does not repeat).
 *   - First hardware poll seeds stable state after internal pull-up settles so
 *     a stuck-low pin at boot cannot trigger motion unexpectedly.
 * ==========================================================================*/

#include "w4_button_ui.h"
#include <stddef.h>

#if W4_ENABLE_BUTTON_UI

#include "w4_contract.h"
#include "w4_nav.h"
#include "w4_rtos.h"
#ifdef W4_MAZE
#include "w4_maze.h"
#endif
#ifdef USE_HAL_DRIVER
#include "stm32f4xx_hal.h"
#endif
#include <math.h>
#include <stdio.h>
#include <string.h>

#define BUTTON_UI_CMD_ID_BASE 200000U

typedef struct {
    bool stable_pressed;
    bool pending;
    uint32_t pending_since_ms;
    uint32_t press_count;
} ButtonDebounce;

static ButtonDebounce s_k1;
static ButtonDebounce s_k2;
static bool s_ready;
static bool s_seeded;
static uint32_t s_local_cmd_seq;
static uint32_t s_k1_triggers;
static uint32_t s_k2_triggers;
static W4ButtonAction s_last_action;

#ifdef W4_MAZE
static uint32_t next_local_cmd_id(void)
{
    ++s_local_cmd_seq;
    return BUTTON_UI_CMD_ID_BASE + s_local_cmd_seq;
}
#endif

static bool debounce_update(ButtonDebounce *b, bool raw_pressed, uint32_t now_ms)
{
    if (raw_pressed == b->stable_pressed) {
        b->pending = false;
        return false;
    }
    if (!b->pending) {
        b->pending = true;
        b->pending_since_ms = now_ms;
        return false;
    }
    if ((uint32_t)(now_ms - b->pending_since_ms) < W4_BTN_DEBOUNCE_MS) {
        return false;
    }
    b->stable_pressed = raw_pressed;
    b->pending = false;
    if (raw_pressed) {
        ++b->press_count;
        return true;
    }
    return false;
}

#ifdef W4_MAZE
static bool submit_maze_command(W4CmdType type, float x_m, float y_m,
                                bool require_pose_configured,
                                uint32_t *out_cmd_id)
{
    if (!W4HardwareReady()) {
        return false;
    }
    W4Pose p;
    if (!W4Pose_GetSnapshot(&p) || !p.valid) {
        return false;
    }

    uint32_t k = W4Port_Lock();
    bool busy = w4_stop_pending || w4_reset_pending ||
                w4_nav.state == W4_PLANNING || w4_nav.state == W4_TRACKING;
    bool allowed = require_pose_configured
                       ? w4_pose_configured
                       : (w4_pose_configured || w4_nav.state == W4_ARRIVED);
    if (busy || !allowed) {
        W4Port_Unlock(k);
        return false;
    }

    W4State prev_state = w4_nav.state;
    uint32_t prev_cmd_id = w4_nav.cmd_id;
    float prev_tx = w4_nav.target_x;
    float prev_ty = w4_nav.target_y;
    uint32_t prev_fault = w4_nav.fault;

    uint32_t cmd_id = next_local_cmd_id();
    w4_nav.state = W4_PLANNING;
    w4_nav.cmd_id = cmd_id;
    w4_nav.target_x = x_m;
    w4_nav.target_y = y_m;
    w4_nav.fault = 0U;
    W4Port_Unlock(k);

    W4Command c = {
        .cmd_id = cmd_id,
        .type = type,
        .x_m = x_m,
        .y_m = y_m
    };
    if (osMessageQueuePut(Q_Cmd, &c, 0U, 0U) != osOK) {
        k = W4Port_Lock();
        ++w4_stats.cmd_full;
        if (w4_nav.cmd_id == cmd_id) {
            w4_nav.state = prev_state;
            w4_nav.cmd_id = prev_cmd_id;
            w4_nav.target_x = prev_tx;
            w4_nav.target_y = prev_ty;
            w4_nav.fault = prev_fault;
        }
        W4Port_Unlock(k);
        W4Ack(cmd_id, "REJECTED", "CMD_QUEUE_FULL");
        return false;
    }

    if (out_cmd_id != NULL) {
        *out_cmd_id = cmd_id;
    }
    return true;
}

static void try_trigger_round(uint32_t now_ms)
{
    uint32_t k = W4Port_Lock();
    bool has_bt_goal = w4_bt_goal_valid;
    float tx = has_bt_goal ? w4_bt_goal_x : W4_BTN_DEFAULT_GOAL_X_M;
    float ty = has_bt_goal ? w4_bt_goal_y : W4_BTN_DEFAULT_GOAL_Y_M;
    W4Port_Unlock(k);

    if (!isfinite(tx) || !isfinite(ty) || fabsf(tx) > 5.0f || fabsf(ty) > 5.0f) {
        tx = W4_BTN_DEFAULT_GOAL_X_M;
        ty = W4_BTN_DEFAULT_GOAL_Y_M;
    }

    uint32_t cmd_id = 0U;
    if (!submit_maze_command(W4_CMD_ROUND, tx, ty, true, &cmd_id)) {
        return;
    }

    k = W4Port_Lock();
    ++s_k1_triggers;
    s_last_action = W4_BTN_ACTION_K1_ROUND;
    W4Port_Unlock(k);

    char line[96];
    int n = snprintf(line, sizeof line, "D,%lu,BTN_K1_ROUND,%lu,%ld,%ld\n",
                     (unsigned long)now_ms, (unsigned long)cmd_id,
                     (long)lroundf(tx * 1000.0f), (long)lroundf(ty * 1000.0f));
    if (n > 0 && n < (int)sizeof line) {
        (void)W4Telemetry_SubmitLine(line, (uint16_t)n);
    }
}

static void try_trigger_return(uint32_t now_ms)
{
    float hx = 0.0f;
    float hy = 0.0f;
    W4Maze_GetHome(&hx, &hy);

    uint32_t cmd_id = 0U;
    if (!submit_maze_command(W4_CMD_RETURN, hx, hy, false, &cmd_id)) {
        return;
    }

    uint32_t k = W4Port_Lock();
    ++s_k2_triggers;
    s_last_action = W4_BTN_ACTION_K2_RETURN;
    W4Port_Unlock(k);

    char line[96];
    int n = snprintf(line, sizeof line, "D,%lu,BTN_K2_RETURN,%lu,%ld,%ld\n",
                     (unsigned long)now_ms, (unsigned long)cmd_id,
                     (long)lroundf(hx * 1000.0f), (long)lroundf(hy * 1000.0f));
    if (n > 0 && n < (int)sizeof line) {
        (void)W4Telemetry_SubmitLine(line, (uint16_t)n);
    }
}
#endif /* W4_MAZE */

#ifdef USE_HAL_DRIVER
static void enable_gpio_clock(GPIO_TypeDef *port)
{
    if (port == GPIOA) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
    } else if (port == GPIOB) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    } else if (port == GPIOC) {
        __HAL_RCC_GPIOC_CLK_ENABLE();
    } else if (port == GPIOD) {
        __HAL_RCC_GPIOD_CLK_ENABLE();
    }
}
#endif

void W4ButtonUi_ResetState(bool k1_initial_pressed, bool k2_initial_pressed)
{
    uint32_t k = W4Port_Lock();
    memset(&s_k1, 0, sizeof s_k1);
    memset(&s_k2, 0, sizeof s_k2);
    s_k1.stable_pressed = k1_initial_pressed;
    s_k2.stable_pressed = k2_initial_pressed;
    s_seeded = true;
    s_ready = true;
    s_local_cmd_seq = 0U;
    s_k1_triggers = 0U;
    s_k2_triggers = 0U;
    s_last_action = W4_BTN_ACTION_NONE;
    W4Port_Unlock(k);
}

bool W4ButtonUi_Init(void)
{
    uint32_t k = W4Port_Lock();
    memset(&s_k1, 0, sizeof s_k1);
    memset(&s_k2, 0, sizeof s_k2);
    s_seeded = false;
    s_ready = false;
    s_local_cmd_seq = 0U;
    s_k1_triggers = 0U;
    s_k2_triggers = 0U;
    s_last_action = W4_BTN_ACTION_NONE;
    W4Port_Unlock(k);

#ifdef USE_HAL_DRIVER
    GPIO_InitTypeDef gpio = {0};
    enable_gpio_clock(W4_BTN_K1_GPIO_PORT);
    enable_gpio_clock(W4_BTN_K2_GPIO_PORT);

    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = W4_BTN_GPIO_PULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin = W4_BTN_K1_GPIO_PIN;
    HAL_GPIO_Init(W4_BTN_K1_GPIO_PORT, &gpio);

    gpio.Pin = W4_BTN_K2_GPIO_PIN;
    HAL_GPIO_Init(W4_BTN_K2_GPIO_PORT, &gpio);
#endif

    s_ready = true;
    return true;
}

void W4ButtonUi_Step(uint32_t now_ms, bool k1_raw_pressed, bool k2_raw_pressed)
{
    if (!s_ready) {
        return;
    }

    if (!s_seeded) {
        s_k1.stable_pressed = k1_raw_pressed;
        s_k1.pending = false;
        s_k2.stable_pressed = k2_raw_pressed;
        s_k2.pending = false;
        s_seeded = true;
        return;
    }

    bool k1_edge = debounce_update(&s_k1, k1_raw_pressed, now_ms);
    bool k2_edge = debounce_update(&s_k2, k2_raw_pressed, now_ms);

#ifdef W4_MAZE
    if (k2_edge) {
        try_trigger_return(now_ms);
    } else if (k1_edge) {
        try_trigger_round(now_ms);
    }
#else
    (void)k1_edge;
    (void)k2_edge;
#endif
}

void W4ButtonUi_Poll(uint32_t now_ms)
{
    if (!s_ready) {
        return;
    }
#ifdef USE_HAL_DRIVER
    bool k1_raw = HAL_GPIO_ReadPin(W4_BTN_K1_GPIO_PORT, W4_BTN_K1_GPIO_PIN) == W4_BTN_ACTIVE_LEVEL;
    bool k2_raw = HAL_GPIO_ReadPin(W4_BTN_K2_GPIO_PORT, W4_BTN_K2_GPIO_PIN) == W4_BTN_ACTIVE_LEVEL;
    W4ButtonUi_Step(now_ms, k1_raw, k2_raw);
#else
    (void)now_ms;
#endif
}

bool W4ButtonUi_GetSnapshot(W4ButtonUiSnapshot *out)
{
    if (out == NULL) {
        return false;
    }
    uint32_t k = W4Port_Lock();
    out->ready = s_ready;
    out->k1_pressed = s_k1.stable_pressed;
    out->k2_pressed = s_k2.stable_pressed;
    out->k1_presses = s_k1.press_count;
    out->k2_presses = s_k2.press_count;
    out->k1_triggers = s_k1_triggers;
    out->k2_triggers = s_k2_triggers;
    out->last_action = s_last_action;
    W4Port_Unlock(k);
    return s_ready;
}

#else /* W4_ENABLE_BUTTON_UI == 0 */

bool W4ButtonUi_Init(void) { return true; }
void W4ButtonUi_Poll(uint32_t now_ms) { (void)now_ms; }
void W4ButtonUi_Step(uint32_t now_ms, bool k1_raw_pressed, bool k2_raw_pressed)
{
    (void)now_ms;
    (void)k1_raw_pressed;
    (void)k2_raw_pressed;
}
void W4ButtonUi_ResetState(bool k1_initial_pressed, bool k2_initial_pressed)
{
    (void)k1_initial_pressed;
    (void)k2_initial_pressed;
}
bool W4ButtonUi_GetSnapshot(W4ButtonUiSnapshot *out)
{
    if (out != NULL) {
        *out = (W4ButtonUiSnapshot){0};
    }
    return false;
}

#endif /* W4_ENABLE_BUTTON_UI */
