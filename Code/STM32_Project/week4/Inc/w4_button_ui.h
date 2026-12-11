#ifndef W4_BUTTON_UI_H
#define W4_BUTTON_UI_H

#include <stdbool.h>
#include <stdint.h>

/* ============================================================================
 * w4_button_ui.h — Standalone K1/K2 Hardware Button Module
 *
 * Minimal, isolated add-on for STM32F446RE (Week4 Maze):
 *   - Hardware (active-low to GND with internal GPIO_PULLUP):
 *       * K1 (Start round-trip / ROUND): CN10-34 -> PC4 (next to CN10-33 PA10)
 *       * K2 (Return home / RETURN):     CN10-6  -> PC5 (next to CN10-5 PB9)
 *   - Pure GPIO digital input polling (no EXTI/IRQ/DMA) + 100 ms symmetric
 *     software debounce, polled at 50 Hz (20 ms) from W4BluetoothTxTask.
 *   - Safety & state-machine rules:
 *       * K1 and K2 are active ONLY when stationary/arrived (ignored while
 *         PLANNING, TRACKING, stopping, or resetting).
 *       * K1 requires START/RESET to have been applied since boot; otherwise
 *         ignored silently so the car never starts unconfigured.
 *       * K1 reuses the last Bluetooth ROUND/MAZE goal when available, falling
 *         back to the default 5x5 exit cell (2,3) = (1.75, 2.45) m.
 *       * K2 sends RETURN to the active HOME pose when stationary/arrived.
 *   - Compile with --define W4_ENABLE_BUTTON_UI=0 to disable completely.
 * ==========================================================================*/

#ifndef W4_ENABLE_BUTTON_UI
#define W4_ENABLE_BUTTON_UI 1
#endif

/* Software debounce duration in milliseconds (both press and release). */
#ifndef W4_BTN_DEBOUNCE_MS
#define W4_BTN_DEBOUNCE_MS 100U
#endif

/* Default round-trip destination when Bluetooth has not set a ROUND/MAZE goal
 * yet: standard 5x5 maze exit cell (2, 3) center = ((2+0.5)*0.7, (3+0.5)*0.7). */
#ifndef W4_BTN_DEFAULT_GOAL_X_M
#define W4_BTN_DEFAULT_GOAL_X_M 1.75f
#endif
#ifndef W4_BTN_DEFAULT_GOAL_Y_M
#define W4_BTN_DEFAULT_GOAL_Y_M 2.45f
#endif

/* STM32 pinout macros (active only when HAL driver headers are present). */
#ifndef W4_BTN_K1_GPIO_PORT
#define W4_BTN_K1_GPIO_PORT GPIOC
#endif
#ifndef W4_BTN_K1_GPIO_PIN
#define W4_BTN_K1_GPIO_PIN GPIO_PIN_4
#endif
#ifndef W4_BTN_K2_GPIO_PORT
#define W4_BTN_K2_GPIO_PORT GPIOC
#endif
#ifndef W4_BTN_K2_GPIO_PIN
#define W4_BTN_K2_GPIO_PIN GPIO_PIN_5
#endif
#ifndef W4_BTN_GPIO_PULL
#define W4_BTN_GPIO_PULL GPIO_PULLUP
#endif
#ifndef W4_BTN_ACTIVE_LEVEL
#define W4_BTN_ACTIVE_LEVEL GPIO_PIN_RESET
#endif

typedef enum {
    W4_BTN_ACTION_NONE = 0,
    W4_BTN_ACTION_K1_ROUND = 1,
    W4_BTN_ACTION_K2_RETURN = 2
} W4ButtonAction;

typedef struct {
    bool ready;
    bool k1_pressed;
    bool k2_pressed;
    uint32_t k1_presses;
    uint32_t k2_presses;
    uint32_t k1_triggers;
    uint32_t k2_triggers;
    W4ButtonAction last_action;
} W4ButtonUiSnapshot;

/* Call once from W4Integration_Start() before W4Rtos_Init(). */
bool W4ButtonUi_Init(void);

/* Call periodically (20 ms / 50 Hz) from W4BluetoothTxTask. */
void W4ButtonUi_Poll(uint32_t now_ms);

/* Hardware-independent debounce + dispatch step (also used by unit tests). */
void W4ButtonUi_Step(uint32_t now_ms, bool k1_raw_pressed, bool k2_raw_pressed);

/* Reset software debounce state with explicit initial button levels. */
void W4ButtonUi_ResetState(bool k1_initial_pressed, bool k2_initial_pressed);

/* Thread-safe snapshot of button states and counters. */
bool W4ButtonUi_GetSnapshot(W4ButtonUiSnapshot *out);

#endif /* W4_BUTTON_UI_H */
