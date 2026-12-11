#ifndef W4_ADC_UI_H
#define W4_ADC_UI_H

#include <stdbool.h>
#include <stdint.h>

/* ============================================================================
 * w4_adc_ui.h — Standalone ADC1 Potentiometer Demo Speed-Limit Module
 *
 * Minimal, isolated add-on for STM32F446RE (Week4):
 *   - Hardware: PA0 (NUCLEO CN8-1 / Arduino A0 / ADC1_IN0), 3.3 V & GND.
 *   - Single-shot polling (no DMA, no IRQ) at 20 Hz from W4BluetoothTxTask.
 *   - Motor & Bluetooth protection:
 *       * Active ONLY while navigation is stationary (not PLANNING/TRACKING,
 *         not stopping/resetting). Never commands motors directly.
 *       * Re-anchors baseline at boot, after driving, and whenever Bluetooth
 *         SPEED,v updates w4_cruise_request, preventing any dual-source fight.
 *       * Strictly clamps speed to [0.08, min(w4_config.max_v, 0.40)] m/s.
 *   - Compile with --define W4_ENABLE_ADC_UI=0 to remove completely.
 * ==========================================================================*/

#ifndef W4_ENABLE_ADC_UI
#define W4_ENABLE_ADC_UI 1
#endif

/* Set to 1 only when debugging raw 12-bit ADC counts via 1 Hz D frames. */
#ifndef W4_ADC_UI_ENABLE_RAW_DIAG
#define W4_ADC_UI_ENABLE_RAW_DIAG 0
#endif

/* Potentiometer pin & ADC1 channel (CN8-1 / Arduino A0 -> PA0 / ADC1_IN0). */
#ifndef W4_ADC_UI_GPIO_PORT
#define W4_ADC_UI_GPIO_PORT GPIOA
#endif
#ifndef W4_ADC_UI_POT_PIN
#define W4_ADC_UI_POT_PIN GPIO_PIN_0
#endif
#ifndef W4_ADC_UI_POT_CHANNEL
#define W4_ADC_UI_POT_CHANNEL ADC_CHANNEL_0
#endif

/* Potentiometer calibration & change-detection deadband (12-bit counts). */
#ifndef W4_ADC_POT_MIN_RAW
#define W4_ADC_POT_MIN_RAW 100U
#endif
#ifndef W4_ADC_POT_MAX_RAW
#define W4_ADC_POT_MAX_RAW 3995U
#endif
#ifndef W4_ADC_POT_DEADBAND
#define W4_ADC_POT_DEADBAND 100.0f
#endif

/* Hard safety speed limits enforced by this module (m/s). */
#ifndef W4_ADC_POT_MIN_SPEED_MPS
#define W4_ADC_POT_MIN_SPEED_MPS 0.08f
#endif
#ifndef W4_ADC_POT_MAX_SPEED_MPS
#define W4_ADC_POT_MAX_SPEED_MPS 0.40f
#endif

typedef struct {
    uint16_t pot_raw;
    float speed_mps;
    bool ready;
    bool locked_moving;
} W4AdcUiSnapshot;

/* Call once from W4Integration_Start() before W4Rtos_Init(). */
bool W4AdcUi_Init(void);

/* Call periodically (~50 ms / 20 Hz) from W4BluetoothTxTask. */
void W4AdcUi_Poll(uint32_t now_ms);

/* Thread-safe snapshot of potentiometer module state. */
bool W4AdcUi_GetSnapshot(W4AdcUiSnapshot *out);

#endif /* W4_ADC_UI_H */
