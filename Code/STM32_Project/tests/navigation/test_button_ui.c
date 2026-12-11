#include "w4_button_ui.h"
#include "w4_maze.h"
#include "w4_rtos.h"
#include "w4_integration.h"
#include <assert.h>
#include <math.h>
#include <string.h>

extern uint32_t test_ms;
extern char test_ack[96];

static void send_bt(const char *s)
{
    while (*s) {
        W4Bt_OnByteISR((uint8_t)*s++);
    }
    W4Bt_Process();
}

static void step_stop_and_drain(void)
{
    send_bt("STOP\n");
    for (unsigned i = 0; i < 4U; ++i) {
        test_ms += 10U;
        W4Control_Step(test_ms);
        W4Path_Poll();
    }
    assert(!w4_stop_pending);
    assert(w4_nav.state == W4_STOPPED);
}

static void press_k1_ms(uint32_t duration_ms)
{
    for (uint32_t elapsed = 0; elapsed <= duration_ms; elapsed += 20U) {
        W4ButtonUi_Step(test_ms, true, false);
        if (elapsed < duration_ms) {
            test_ms += 20U;
        }
    }
}

static void press_k2_ms(uint32_t duration_ms)
{
    for (uint32_t elapsed = 0; elapsed <= duration_ms; elapsed += 20U) {
        W4ButtonUi_Step(test_ms, false, true);
        if (elapsed < duration_ms) {
            test_ms += 20U;
        }
    }
}

static void release_both_ms(uint32_t duration_ms)
{
    for (uint32_t elapsed = 0; elapsed <= duration_ms; elapsed += 20U) {
        W4ButtonUi_Step(test_ms, false, false);
        if (elapsed < duration_ms) {
            test_ms += 20U;
        }
    }
}

int main(void)
{
    W4ButtonUiSnapshot snap;
    W4Command cmd;

    test_ms = 100U;
    W4Calibration_Apply();
    W4Nav_Init();
    assert(W4HardwareReady());
    assert(!w4_pose_configured);
    assert(!w4_bt_goal_valid);

    /* 1. Stuck-low at boot must NOT trigger motion. */
    assert(W4ButtonUi_Init());
    W4ButtonUi_Step(test_ms, true, true);   /* First sample seeds initial state */
    test_ms += 200U;
    W4ButtonUi_Step(test_ms, true, true);
    assert(w4_nav.state == W4_IDLE);
    assert(osMessageQueueGetCount(Q_Cmd) == 0U);
    test_ms += 20U;
    release_both_ms(120U);

    /* 2. Before START/RESET, pressing K1 or K2 does nothing (car stays IDLE). */
    test_ms += 20U;
    press_k1_ms(140U);
    assert(w4_nav.state == W4_IDLE);
    assert(osMessageQueueGetCount(Q_Cmd) == 0U);
    assert(W4ButtonUi_GetSnapshot(&snap));
    assert(snap.k1_presses == 1U && snap.k1_triggers == 0U);
    test_ms += 20U;
    release_both_ms(120U);

    test_ms += 20U;
    press_k2_ms(140U);
    assert(w4_nav.state == W4_IDLE);
    assert(osMessageQueueGetCount(Q_Cmd) == 0U);
    assert(W4ButtonUi_GetSnapshot(&snap));
    assert(snap.k2_presses == 1U && snap.k2_triggers == 0U);
    test_ms += 20U;
    release_both_ms(120U);

    /* 3. Configure start via Bluetooth START,0,1,N -> home=(0.35, 1.05). */
    send_bt("START,0,1,N\n");
    assert(strstr(test_ack, "START_PENDING"));
    test_ms += 10U;
    W4Control_Step(test_ms);
    assert(w4_pose_configured);
    assert(w4_nav.state == W4_STOPPED);

    /* 4. Bounce rejection: < 100 ms glitch on K1 must NOT trigger. */
    test_ms += 20U;
    press_k1_ms(80U);
    assert(w4_nav.state == W4_STOPPED);
    assert(osMessageQueueGetCount(Q_Cmd) == 0U);
    test_ms += 20U;
    W4ButtonUi_Step(test_ms, false, false); /* Drop resets debounce timer */
    test_ms += 20U;
    press_k1_ms(60U);
    assert(w4_nav.state == W4_STOPPED);
    assert(osMessageQueueGetCount(Q_Cmd) == 0U);
    test_ms += 20U;
    release_both_ms(120U);

    /* 5. Valid >= 100 ms K1 press launches default ROUND (1.75, 2.45). */
    test_ms += 20U;
    press_k1_ms(100U);
    assert(w4_nav.state == W4_PLANNING);
    assert(fabsf(w4_nav.target_x - 1.75f) < 1e-4f);
    assert(fabsf(w4_nav.target_y - 2.45f) < 1e-4f);
    assert(osMessageQueueGet(Q_Cmd, &cmd, 0U, 0U) == osOK);
    assert(cmd.type == W4_CMD_ROUND);
    assert(fabsf(cmd.x_m - 1.75f) < 1e-4f);
    assert(fabsf(cmd.y_m - 2.45f) < 1e-4f);
    assert(W4ButtonUi_GetSnapshot(&snap));
    assert(snap.k1_triggers == 1U && snap.last_action == W4_BTN_ACTION_K1_ROUND);

    /* Holding K1 longer must NOT re-trigger. */
    test_ms += 200U;
    W4ButtonUi_Step(test_ms, true, false);
    assert(osMessageQueueGetCount(Q_Cmd) == 0U);
    test_ms += 20U;
    release_both_ms(120U);

    /* 6. While running (PLANNING or TRACKING), BOTH K1 and K2 are ignored. */
    w4_nav.state = W4_TRACKING;
    test_ms += 20U;
    press_k2_ms(140U);
    assert(w4_nav.state == W4_TRACKING);
    assert(osMessageQueueGetCount(Q_Cmd) == 0U);
    assert(W4ButtonUi_GetSnapshot(&snap));
    assert(snap.k2_triggers == 0U);
    test_ms += 20U;
    release_both_ms(120U);

    test_ms += 20U;
    press_k1_ms(140U);
    assert(w4_nav.state == W4_TRACKING);
    assert(osMessageQueueGetCount(Q_Cmd) == 0U);
    assert(W4ButtonUi_GetSnapshot(&snap));
    assert(snap.k1_triggers == 1U);
    test_ms += 20U;
    release_both_ms(120U);

    /* 7. When ARRIVED (stationary), K2 triggers RETURN to START home (0.35, 1.05). */
    w4_nav.state = W4_ARRIVED;
    test_ms += 20U;
    press_k2_ms(100U);
    assert(w4_nav.state == W4_PLANNING);
    assert(fabsf(w4_nav.target_x - 0.35f) < 1e-4f);
    assert(fabsf(w4_nav.target_y - 1.05f) < 1e-4f);
    assert(osMessageQueueGet(Q_Cmd, &cmd, 0U, 0U) == osOK);
    assert(cmd.type == W4_CMD_RETURN);
    assert(fabsf(cmd.x_m - 0.35f) < 1e-4f);
    assert(fabsf(cmd.y_m - 1.05f) < 1e-4f);
    assert(W4ButtonUi_GetSnapshot(&snap));
    assert(snap.k2_triggers == 1U && snap.last_action == W4_BTN_ACTION_K2_RETURN);
    test_ms += 20U;
    release_both_ms(120U);

    /* 8. Bluetooth MAZE/ROUND updates remembered goal; subsequent K1 reuses it. */
    step_stop_and_drain();
    send_bt("MAZE,2.45,1.05\n");
    assert(w4_bt_goal_valid);
    assert(fabsf(w4_bt_goal_x - 2.45f) < 1e-4f);
    assert(fabsf(w4_bt_goal_y - 1.05f) < 1e-4f);
    step_stop_and_drain();

    /* Re-running START preserves remembered Bluetooth goal for K1. */
    send_bt("START,0,1,N\n");
    test_ms += 10U;
    W4Control_Step(test_ms);
    assert(w4_pose_configured);
    assert(w4_nav.state == W4_STOPPED);

    test_ms += 20U;
    press_k1_ms(100U);
    assert(w4_nav.state == W4_PLANNING);
    assert(osMessageQueueGet(Q_Cmd, &cmd, 0U, 0U) == osOK);
    assert(cmd.type == W4_CMD_ROUND);
    assert(fabsf(cmd.x_m - 2.45f) < 1e-4f);
    assert(fabsf(cmd.y_m - 1.05f) < 1e-4f);
    test_ms += 20U;
    release_both_ms(120U);

    /* 9. Simultaneous K1+K2 press prioritizes K2 (RETURN). */
    step_stop_and_drain();
    for (uint32_t elapsed = 0; elapsed <= 100U; elapsed += 20U) {
        W4ButtonUi_Step(test_ms, true, true);
        if (elapsed < 100U) {
            test_ms += 20U;
        }
    }
    assert(w4_nav.state == W4_PLANNING);
    assert(osMessageQueueGet(Q_Cmd, &cmd, 0U, 0U) == osOK);
    assert(cmd.type == W4_CMD_RETURN);
    assert(fabsf(cmd.x_m - 0.35f) < 1e-4f);
    assert(fabsf(cmd.y_m - 1.05f) < 1e-4f);

    return 0;
}
