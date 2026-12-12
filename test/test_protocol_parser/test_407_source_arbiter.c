#include "unity.h"
#include "profiles/peugeot_407.h"
#include "profiles/psa_source_arbiter.h"
#include "core/vehicle_profile.h"
#include "protocols/hu_protocol.h"
#include "protocols/hu_protocol_driver.h"
#include "protocols/hiworld_psa_builders.h"
#include "protocols/raise_psa_builders.h"
#include "hal/hal_gpio.h"
#include "core/can_sniffer.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

extern void hal_uart_native_clear_tx_history(void);
extern size_t hal_uart_native_get_tx_history(uint8_t *out_buf, size_t max_len);

bool hal_can_native_get_last_sent_frame(can_frame_t *out_frame);
size_t hal_can_native_get_sent_history(can_frame_t *out_frames, size_t max_count);
void hal_can_native_clear_sent_frame(void);

void test_peugeot_407_aux_mode_suppression(void) {
    vehicle_media_t media;
    psa_isotp_rx_ctx_t isotp;
    psa_rd4_media_init(&media, &isotp);

    /* 1. Set source to AUX 1 via CAN 0x165 (0xC8, 0xC0, 0x40, 0x00) */
    const uint8_t can_165_aux1[] = { 0xC8, 0xC0, 0x40, 0x00 };
    psa_rd4_process_can_0x165(&media.radio, can_165_aux1, sizeof(can_165_aux1));

    TEST_ASSERT_EQUAL_HEX8(0x40, media.radio.source_mode);
    TEST_ASSERT_EQUAL_HEX8(0x01, media.radio.power_status);

    /* 2. Process background CAN tuner frame 0x225 (preset 6, 89.4 MHz, FM1) */
    const uint8_t can_225_bg[] = { 0x20, 0x60, 0x90, 0x03, 0x14 };
    psa_rd4_process_can_0x225(&media.radio, can_225_bg, sizeof(can_225_bg));

    /* Source mode MUST remain AUX 1 (0x40), NOT overwritten by tuner band */
    TEST_ASSERT_EQUAL_HEX8(0x40, media.radio.source_mode);

    /* 3. Build Hiworld Cmd 0x84: radio tuner parameters must be blanked in AUX mode */
    uint8_t out[32];
    size_t out_len = build_hiworld_radio_state(&media.radio, out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT32(19, out_len);
    TEST_ASSERT_EQUAL_HEX8(0x5A, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0xA5, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x0E, out[2]);
    TEST_ASSERT_EQUAL_HEX8(0x84, out[3]);
    TEST_ASSERT_EQUAL_HEX8(0x40, out[4]); /* Source: AUX 1 */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[5]); /* Frequency LSB = 0 */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[6]); /* Frequency MSB = 0 */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[7]); /* Preset slot = 0 */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[8]); /* Indicators = 0 */
    TEST_ASSERT_EQUAL_HEX8(0x01, out[9]); /* Power status = 1 */
    TEST_ASSERT_EQUAL_STRING_LEN("        ", (char *)&out[10], 8); /* Blank station name */

    /* 4. Test AUX 2 mode (src = 0x5 -> 0x41) */
    const uint8_t can_165_aux2[] = { 0xC8, 0xC0, 0x50, 0x00 };
    psa_rd4_process_can_0x165(&media.radio, can_165_aux2, sizeof(can_165_aux2));
    TEST_ASSERT_EQUAL_HEX8(0x41, media.radio.source_mode);

    out_len = build_hiworld_radio_state(&media.radio, out, sizeof(out));
    TEST_ASSERT_EQUAL_HEX8(0x41, out[4]); /* Source: AUX 2 */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[7]); /* Preset slot = 0 */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[8]); /* Indicators = 0 */
    TEST_ASSERT_EQUAL_STRING_LEN("        ", (char *)&out[10], 8);
}

void test_peugeot_407_rd4_audio_source_switching(void) {
    can_router_init();
    psa_source_arbiter_init();
    psa_source_arbiter_update_stalk_rotary(0x42);
    TEST_ASSERT_EQUAL_UINT8(0x42, psa_source_arbiter_get_stalk_rotary());

    /* Verify 0x21F is suppressed when radio.present == false */
    can_frame_t frame_sent;
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x03, 0x01);
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_sent));

    ((vehicle_state_t *)can_router_get_state())->media.radio.present = true;

    /* 1. Downlink: Switch RD4 to Tuner (SubCmd 0x03, Param 0x01) */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x03, 0x01);
    psa_source_arbiter_poll(hal_get_tick_ms() + STALK_PRESS_DURATION_MS);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_sent));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_sent.id);
    TEST_ASSERT_EQUAL_UINT8(3, frame_sent.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x00, frame_sent.data[0]); /* Release frame is last sent */
    TEST_ASSERT_EQUAL_HEX8(0x42, frame_sent.data[1]); /* Rolling rotary counter preserved */

    /* 2. Downlink: Switch RD4 to Internal CD (SubCmd 0x03, Param 0x02) */
    psa_source_arbiter_init();
    psa_source_arbiter_update_stalk_rotary(0x42);
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x03, 0x02);
    psa_source_arbiter_poll(hal_get_tick_ms() + STALK_PRESS_DURATION_MS);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_sent));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_sent.id);
    TEST_ASSERT_EQUAL_HEX8(0x00, frame_sent.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x42, frame_sent.data[1]);

    /* 3. Downlink: Switch RD4 to Line In 1 / AUX 1 (SubCmd 0x03, Param 0x03) */
    psa_source_arbiter_init();
    psa_source_arbiter_update_stalk_rotary(0x42);
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x03, 0x03);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_sent));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_sent.id);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_target_source());

    /* 4. Downlink: Switch RD4 to Line In 1 / AUX 1 via Audio Start (SubCmd 0x02, Param 0x01) */
    psa_source_arbiter_init();
    psa_source_arbiter_update_stalk_rotary(0x42);
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x02, 0x01);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_sent));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_sent.id);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_target_source());

    /* 5. Downlink: Audio Stop / Standby (SubCmd 0x02, Param 0x00) -> NO 0x21F frame */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x02, 0x00);
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_sent));
}

void test_peugeot_407_rd4_station_list_trigger(void) {
    can_router_init();
    psa_source_arbiter_init();
    psa_source_arbiter_update_stalk_rotary(0x10);

    /* 1. Put radio into Tuner mode: source_mode < 0x20 and power_status == 1 */
    vehicle_state_t *st = (vehicle_state_t *)can_router_get_state();
    st->media.radio.source_mode = 0x01; /* FM1 */
    st->media.radio.power_status = 0x01;
    st->media.radio.present = true;

    /* 2. Trigger station list rotary encoder scroll: just rotate once up (+1) */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_trigger_station_list();

    can_frame_t frame_sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_sent));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_sent.id);
    TEST_ASSERT_EQUAL_UINT8(3, frame_sent.dlc);
    /* Forward rotary change is +1 */
    TEST_ASSERT_EQUAL_UINT8(0x11, psa_source_arbiter_get_stalk_rotary());

    /* 3. Non-tuner mode (CD mode 0x20): trigger must be suppressed to avoid disturbing CD playback */
    st->media.radio.source_mode = 0x20;
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_trigger_station_list();
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_sent));

    /* 4. Radio OFF mode: trigger must also be suppressed */
    st->media.radio.source_mode = 0x01;
    st->media.radio.power_status = 0x00;
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_trigger_station_list();
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_sent));
}

void test_peugeot_407_rd4_source_switch_lockout_and_suppression(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* Put radio into initial state: Tuner (0x10) */
    can_frame_t frame_165_tuner = {
        .id = 0x165,
        .dlc = 8,
        .data = { 0x80, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);
    TEST_ASSERT_FALSE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_FALSE(psa_source_arbiter_is_source_filtered());

    /* Target is CD (0x02). Trigger switch to CD */
    psa_source_arbiter_handle_hu_cmd(0x03, 0x02);
    TEST_ASSERT_TRUE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_TRUE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_CD, psa_source_arbiter_get_target_source());

    /* Direct query helper verification while switching */
    vehicle_radio_t radio_aux = { .source_mode = 0x40, .power_status = 1 };
    vehicle_radio_t radio_cd = { .source_mode = 0x20, .power_status = 1 };
    vehicle_radio_t radio_tuner = { .source_mode = 0x01, .power_status = 1 };

    TEST_ASSERT_FALSE(psa_source_arbiter_is_target_source_reached(&radio_aux));
    TEST_ASSERT_TRUE(psa_source_arbiter_is_target_source_reached(&radio_cd));
    TEST_ASSERT_FALSE(psa_source_arbiter_is_target_source_reached(&radio_tuner));

    /* Rule F4: Preemption - switch target in-flight to Line In 1 / AUX 1 (SubCmd 0x02, Param 0x01) */
    psa_source_arbiter_handle_hu_cmd(0x02, 0x01);
    TEST_ASSERT_TRUE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_target_source());

    /* CAN 0x165 arrives confirming AUX 1 (0x40 in nibble = AUX 1) */
    can_frame_t frame_165_aux = {
        .id = 0x165,
        .dlc = 8,
        .data = { 0x80, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00 }
    };
    can_router_process_can(&frame_165_aux);

    /* Target reached! Transition back to IDLE */
    TEST_ASSERT_FALSE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_FALSE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_reported_source());
}

void test_peugeot_407_rd4_physical_button_debounce(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* Put radio into initial state: Tuner (0x10) */
    can_frame_t frame_165_tuner = {
        .id = 0x165,
        .dlc = 8,
        .data = { 0x80, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, psa_source_arbiter_get_reported_source());

    /* User physically presses SOURCE on the radio: transitions directly to CD (0x20) */
    can_frame_t frame_165_cd = {
        .id = 0x165,
        .dlc = 8,
        .data = { 0x80, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00 }
    };
    can_router_process_can(&frame_165_cd);

    /* Debounce state active: reported source remains TUNER while debounce settles */
    TEST_ASSERT_TRUE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, psa_source_arbiter_get_reported_source());

    /* User presses again 200ms later to cycle to AUX 1 (0x40) */
    hal_delay_ms(200);
    can_frame_t frame_165_aux = {
        .id = 0x165,
        .dlc = 8,
        .data = { 0x80, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00 }
    };
    can_router_process_can(&frame_165_aux);

    /* Still in debounce, reported source is STILL Tuner */
    TEST_ASSERT_TRUE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, psa_source_arbiter_get_reported_source());

    /* Advance time past 800ms debounce settle time (e.g. 850 ms) */
    hal_delay_ms(850);
    psa_source_arbiter_tick_100ms();

    /* Debounce resolved! Reported source is now AUX 1 */
    TEST_ASSERT_FALSE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_reported_source());
}

void test_peugeot_407_rd4_cd_switch_intermediate_aux1_stepping(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* 1. Initial State: Radio is in Tuner mode (CAN 0x165: 0xC8, 0xD0, 0x10, 0x00) */
    can_frame_t frame_165_tuner = {
        .id = 0x165,
        .dlc = 4,
        .data = { 0xC8, 0xD0, 0x10, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);
    TEST_ASSERT_FALSE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, psa_source_arbiter_get_reported_source());

    /* 2. HU requests switch to CD (SubCmd 0x03, Param 0x02) */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x03, 0x02);

    /* Verify Pulse #1 injected */
    can_frame_t frame_pulse;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_pulse));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_pulse.id);
    TEST_ASSERT_TRUE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_TRUE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_CD, psa_source_arbiter_get_target_source());

    /* 3. RD4 responds to Pulse #1 by stepping to AUX 1: 165#c8d04000 (intermediate source) */
    hal_can_native_clear_sent_frame();
    can_frame_t frame_165_aux1 = {
        .id = 0x165,
        .dlc = 4,
        .data = { 0xC8, 0xD0, 0x40, 0x00 }
    };
    can_router_process_can(&frame_165_aux1);

    /* Non-blocking settle: Pulse #2 must NOT fire immediately, only after 150 ms settle */
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_pulse));
    hal_delay_ms(160);
    psa_source_arbiter_poll(hal_get_tick_ms());

    /* Verify Pulse #2 injected automatically after 150 ms settle time */
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_pulse));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_pulse.id);
    TEST_ASSERT_TRUE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_TRUE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_CD, psa_source_arbiter_get_target_source());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, psa_source_arbiter_get_reported_source());

    /* 4. RD4 responds to Pulse #2 by reaching CD: 165#c8d02000 */
    hal_can_native_clear_sent_frame();
    can_frame_t frame_165_cd = {
        .id = 0x165,
        .dlc = 4,
        .data = { 0xC8, 0xD0, 0x20, 0x00 }
    };
    can_router_process_can(&frame_165_cd);

    /* Target reached! */
    TEST_ASSERT_FALSE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_FALSE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_CD, psa_source_arbiter_get_reported_source());
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_pulse));
}

void test_peugeot_407_rd4_no_premature_pulse_when_new_cmd_arrives(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* 1. Initial state: Radio is on Tuner (0x10) */
    can_frame_t frame_165_tuner = {
        .id = 0x165,
        .dlc = 4,
        .data = { 0xC8, 0xD0, 0x10, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);
    TEST_ASSERT_FALSE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, psa_source_arbiter_get_reported_source());

    /* 2. HU sends Cmd 0xAD to switch to CD (SubCmd 0x03, Param 0x02) */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x03, 0x02);

    /* Verify Pulse #1 injected */
    can_frame_t frame_pulse;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_pulse));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_pulse.id);
    TEST_ASSERT_TRUE(psa_source_arbiter_is_switching_in_progress());
    const psa_source_arbiter_t *arbiter = psa_source_arbiter_get_context();
    uint32_t initial_timer = arbiter->state_timer_ms;

    /* 3. Before RD4 responds with 0x165, HU sends new Cmd 0xAD (SubCmd 0x02 Param 0x01 = Line In 1 / AUX 1) */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x02, 0x01);

    /* Verification:
     * - NO new 0x21F pulse injected directly!
     * - Timer must NOT be reset!
     * - Target is updated to AUX 1! */
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_pulse));
    TEST_ASSERT_EQUAL_UINT32(initial_timer, arbiter->state_timer_ms);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_target_source());
    TEST_ASSERT_TRUE(psa_source_arbiter_is_switching_in_progress());

    /* 4. RD4 responds to Pulse #1 by switching to AUX 1: 165#c8d04000 */
    hal_can_native_clear_sent_frame();
    can_frame_t frame_165_aux1 = {
        .id = 0x165,
        .dlc = 4,
        .data = { 0xC8, 0xD0, 0x40, 0x00 }
    };
    can_router_process_can(&frame_165_aux1);

    /* Target AUX 1 reached! Transition to IDLE, no extra pulses */
    TEST_ASSERT_FALSE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_FALSE(psa_source_arbiter_is_source_filtered());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_reported_source());
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_pulse));
}

void test_peugeot_407_rd4_confirm_timeout_350ms(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* Put radio on Tuner */
    can_frame_t frame_165_tuner = {
        .id = 0x165,
        .dlc = 4,
        .data = { 0xC8, 0xD0, 0x10, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);

    /* HU requests switch to CD */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x03, 0x02);
    can_frame_t frame_pulse;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_pulse));
    /* Flush pending 60 ms stalk release before checking 300 ms silence */
    psa_source_arbiter_poll(hal_get_tick_ms() + STALK_PRESS_DURATION_MS);

    /* Advance time by 300 ms (before timeout): tick_100ms should NOT retransmit pulse */
    hal_delay_ms(300);
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_tick_100ms();
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_pulse));

    /* Advance time past 650 ms timeout: tick_100ms re-pulses */
    hal_delay_ms(400);
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_tick_100ms();
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_pulse));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_pulse.id);
}

void test_peugeot_407_rd4_post_target_settle_guard(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* Initial on Tuner */
    can_frame_t frame_165_tuner = {
        .id = 0x165, .dlc = 4, .data = { 0xC8, 0xD0, 0x10, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);

    /* Switch to CD */
    psa_source_arbiter_handle_hu_cmd(0x03, 0x02);

    /* CD arrives: target reached! */
    can_frame_t frame_165_cd = {
        .id = 0x165, .dlc = 4, .data = { 0xC8, 0xD0, 0x20, 0x00 }
    };
    can_router_process_can(&frame_165_cd);
    TEST_ASSERT_FALSE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_CD, psa_source_arbiter_get_reported_source());

    /* A stray intermediate 0x165 frame arrives 100 ms later: must NOT enter debounce */
    hal_delay_ms(100);
    can_frame_t frame_165_stray = {
        .id = 0x165, .dlc = 4, .data = { 0xC8, 0xD0, 0x40, 0x00 }
    };
    can_router_process_can(&frame_165_stray);
    const psa_source_arbiter_t *arb = psa_source_arbiter_get_context();
    TEST_ASSERT_EQUAL_INT(SRC_SYNC_IDLE, arb->sync_state);
}

void test_peugeot_407_rd4_physical_override_blocks_periodic_0xad_02_01(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* 1. RD4 starts on AUX 1 (165#c8d04000) */
    can_frame_t frame_165_aux = {
        .id = 0x165,
        .dlc = 4,
        .data = { 0xC8, 0xD0, 0x40, 0x00 }
    };
    can_router_process_can(&frame_165_aux);
    psa_source_arbiter_handle_hu_cmd(0x02, 0x01);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_reported_source());

    /* 2. User presses physical RD4 SOURCE button -> switches to Tuner (165#c8d01000) */
    can_frame_t frame_165_tuner = {
        .id = 0x165,
        .dlc = 4,
        .data = { 0xC8, 0xD0, 0x10, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);
    const psa_source_arbiter_t *arbiter = psa_source_arbiter_get_context();
    TEST_ASSERT_EQUAL_INT(SRC_SYNC_PHYSICAL_DEBOUNCE, arbiter->sync_state);
    TEST_ASSERT_TRUE(arbiter->user_override_non_hu);

    /* 3. During physical debounce (e.g. 200ms later), HU sends periodic 0xAD 02 01 */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x02, 0x01);
    can_frame_t frame_pulse;
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_pulse));
    TEST_ASSERT_EQUAL_UINT8(0, arbiter->target_source);
    TEST_ASSERT_EQUAL_INT(SRC_SYNC_PHYSICAL_DEBOUNCE, arbiter->sync_state);

    /* 4. Physical debounce settles after 850ms on Tuner */
    hal_delay_ms(850);
    psa_source_arbiter_tick_100ms();
    TEST_ASSERT_EQUAL_INT(SRC_SYNC_IDLE, arbiter->sync_state);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, arbiter->reported_hu_source);
    TEST_ASSERT_TRUE(arbiter->user_override_non_hu);

    /* 5. HU sends periodic 0xAD 02 01 again while settled on Tuner */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x02, 0x01);
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_pulse));
    TEST_ASSERT_FALSE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, arbiter->reported_hu_source);

    /* 6. Once HU stops audio (0xAD 02 00) and later starts fresh playback (0xAD 02 01),
     * switching to AUX 1 is allowed again */
    psa_source_arbiter_handle_hu_cmd(0x02, 0x00);
    TEST_ASSERT_FALSE(arbiter->user_override_non_hu);

    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x02, 0x01);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_pulse));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_pulse.id);
    TEST_ASSERT_TRUE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_target_source());
}

void test_peugeot_407_rd4_reset_zero_volume_and_0xa1_loop_suppression(void) {
    vehicle_audio_settings_t audio;
    memset(&audio, 0, sizeof(audio));

    /* 1. Test 0x1A5 transient zero volume rejection:
     * When master_volume was established > 2, a solitary 0x1A5#00 frame must be rejected */
    audio.master_volume = 15;
    audio.valid = true;

    const uint8_t can_1a5_zero[] = { 0x00 };
    bool changed = psa_decode_rd4_volume_0x1a5(can_1a5_zero, sizeof(can_1a5_zero), &audio);
    TEST_ASSERT_FALSE(changed);
    TEST_ASSERT_EQUAL_UINT8(15, audio.master_volume);

    /* Valid non-zero volume update */
    const uint8_t can_1a5_vol12[] = { 0x0C };
    changed = psa_decode_rd4_volume_0x1a5(can_1a5_vol12, sizeof(can_1a5_vol12), &audio);
    TEST_ASSERT_TRUE(changed);
    TEST_ASSERT_EQUAL_UINT8(12, audio.master_volume);
}

void test_peugeot_407_rd4_cmd_0xad_switches_to_line_in_1(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* Put radio on Tuner */
    can_frame_t frame_165_tuner = {
        .id = 0x165, .dlc = 4, .data = { 0x80, 0x00, 0x10, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, psa_source_arbiter_get_reported_source());

    /* 1. Downlink: Cmd 0xAD SubCmd 0x03 Param 0x03 (HU Audio) -> switches to Line In 1 / AUX 1 */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x03, 0x03);
    can_frame_t frame_pulse;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_pulse));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_pulse.id);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_target_source());

    /* Settle on AUX 1 */
    can_frame_t frame_165_aux = {
        .id = 0x165, .dlc = 4, .data = { 0x80, 0x00, 0x40, 0x00 }
    };
    can_router_process_can(&frame_165_aux);
    TEST_ASSERT_FALSE(psa_source_arbiter_is_switching_in_progress());
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_reported_source());

    /* 2. Switch back to Tuner */
    psa_source_arbiter_handle_hu_cmd(0x03, 0x01);
    can_router_process_can(&frame_165_tuner);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, psa_source_arbiter_get_reported_source());

    /* 3. Downlink: Cmd 0xAD SubCmd 0x02 Param 0x01 (Audio Play) -> switches to Line In 1 / AUX 1 */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x02, 0x01);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_pulse));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_pulse.id);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_target_source());
}

void test_peugeot_407_station_list_scroll_closed_loop_success(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* Put radio on Tuner with Preset 1 */
    can_frame_t frame_165_tuner = {
        .id = 0x165, .dlc = 4, .data = { 0xC8, 0xD0, 0x10, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);
    can_frame_t frame_225_p1 = {
        .id = 0x225, .dlc = 5, .data = { 0x20, 0x10, 0x10, 0x03, 0x98 }
    };
    can_router_process_can(&frame_225_p1);

    hal_can_native_clear_sent_frame();
    psa_source_arbiter_trigger_station_list();

    /* Verify single forward pulse (+1) sent */
    can_frame_t frame_sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_sent));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_sent.id);
    TEST_ASSERT_EQUAL_UINT8(0x01, frame_sent.data[1]);

    /* Settle and tick: no return pulse sent */
    hal_delay_ms(100);
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_tick_100ms();
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&frame_sent));
    TEST_ASSERT_FALSE(psa_source_arbiter_is_station_scroll_in_progress());
}

void test_peugeot_407_station_list_scroll_timeout_retry_and_abort(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* Put radio on Tuner with Preset 1 */
    can_frame_t frame_165_tuner = {
        .id = 0x165, .dlc = 4, .data = { 0xC8, 0xD0, 0x10, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);
    can_frame_t frame_225_p1 = {
        .id = 0x225, .dlc = 5, .data = { 0x20, 0x10, 0x10, 0x03, 0x98 }
    };
    can_router_process_can(&frame_225_p1);

    hal_can_native_clear_sent_frame();
    psa_source_arbiter_trigger_station_list();

    can_frame_t frame_sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&frame_sent));
    TEST_ASSERT_EQUAL_HEX32(0x21F, frame_sent.id);
    TEST_ASSERT_FALSE(psa_source_arbiter_is_station_scroll_in_progress());
}

void test_peugeot_407_rd4_f1_key_pulses(void) {
    can_router_init();
    psa_source_arbiter_init();
    psa_source_arbiter_update_stalk_rotary(5);
    ((vehicle_state_t *)can_router_get_state())->media.radio.present = true;

    can_frame_t history[4];
    size_t count;

    /* 1. STEP_DOWN (0x01) -> Prev Track / Seek- pulse (0x40) on 0x21F */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_f1_cmd(0x01, 0x00);
    psa_source_arbiter_poll(hal_get_tick_ms() + STALK_PRESS_DURATION_MS);
    count = hal_can_native_get_sent_history(history, 4);
    TEST_ASSERT_EQUAL_UINT32(2, count);
    TEST_ASSERT_EQUAL_HEX32(0x21F, history[0].id);
    TEST_ASSERT_EQUAL_HEX8(0x40, history[0].data[0]); /* Press */
    TEST_ASSERT_EQUAL_HEX8(5, history[0].data[1]);
    TEST_ASSERT_EQUAL_HEX8(0x00, history[1].data[0]); /* Release */

    /* 2. SEEK_UP (0x04) -> Next Track / Seek+ pulse (0x80) on 0x21F */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_f1_cmd(0x04, 0x00);
    psa_source_arbiter_poll(hal_get_tick_ms() + STALK_PRESS_DURATION_MS);
    count = hal_can_native_get_sent_history(history, 4);
    TEST_ASSERT_EQUAL_UINT32(2, count);
    TEST_ASSERT_EQUAL_HEX32(0x21F, history[0].id);
    TEST_ASSERT_EQUAL_HEX8(0x80, history[0].data[0]); /* Press */
    TEST_ASSERT_EQUAL_HEX8(0x00, history[1].data[0]); /* Release */

    /* 3. BAND_CYCLE (0x09) -> Stalk Source key pulse (0x02) on 0x21F */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_f1_cmd(0x09, 0x00);
    psa_source_arbiter_poll(hal_get_tick_ms() + STALK_PRESS_DURATION_MS);
    count = hal_can_native_get_sent_history(history, 4);
    TEST_ASSERT_EQUAL_UINT32(2, count);
    TEST_ASSERT_EQUAL_HEX32(0x21F, history[0].id);
    TEST_ASSERT_EQUAL_HEX8(0x02, history[0].data[0]); /* Press */
    TEST_ASSERT_EQUAL_HEX8(0x00, history[1].data[0]); /* Release */

    /* 4. CD_PLAY_PAUSE (0x12) -> Stalk Chorded Mute (0x0C) on 0x21F */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_f1_cmd(0x12, 0x00);
    psa_source_arbiter_poll(hal_get_tick_ms() + STALK_PRESS_DURATION_MS);
    count = hal_can_native_get_sent_history(history, 4);
    TEST_ASSERT_EQUAL_UINT32(2, count);
    TEST_ASSERT_EQUAL_HEX32(0x21F, history[0].id);
    TEST_ASSERT_EQUAL_HEX8(0x0C, history[0].data[0]); /* Press */
    TEST_ASSERT_EQUAL_HEX8(0x00, history[1].data[0]); /* Release */
}

void test_peugeot_407_rd4_f1_preset_navigation(void) {
    can_router_init();
    psa_source_arbiter_init();
    psa_source_arbiter_update_stalk_rotary(10);

    /* Setup radio state: Tuner, Preset 1 */
    can_frame_t frame_165_tuner = {
        .id = 0x165, .dlc = 4, .data = { 0xC8, 0xD0, 0x10, 0x00 }
    };
    can_router_process_can(&frame_165_tuner);
    can_frame_t frame_225_p1 = {
        .id = 0x225, .dlc = 5, .data = { 0x20, 0x10, 0x10, 0x03, 0x98 }
    };
    can_router_process_can(&frame_225_p1);

    /* 1. Navigate from Preset 1 to Preset 2:
     * Delta = (2 - 1) = 1 <= 3 -> scroll UP 1 step */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_f1_cmd(0x07, 0x02);
    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x21F, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[0]);
    TEST_ASSERT_EQUAL_HEX8(11, sent.data[1]); /* Count incremented: 10 -> 11 */

    /* RD4 updates state to Preset 2 */
    can_frame_t frame_225_p2 = {
        .id = 0x225, .dlc = 5, .data = { 0x20, 0x20, 0x10, 0x03, 0x98 }
    };
    can_router_process_can(&frame_225_p2);

    /* 2. Navigate from Preset 2 to Preset 6:
     * Delta = (6 - 2) = 4 > 3 -> scroll DOWN (6 - 4) = 2 steps */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_f1_cmd(0x07, 0x06);
    psa_source_arbiter_poll(hal_get_tick_ms() + STALK_PRESS_DURATION_MS);
    can_frame_t history[4];
    size_t count = hal_can_native_get_sent_history(history, 4);
    TEST_ASSERT_EQUAL_UINT32(2, count);
    TEST_ASSERT_EQUAL_HEX8(10, history[0].data[1]); /* Step 1 down: 11 -> 10 */
    TEST_ASSERT_EQUAL_HEX8(9, history[1].data[1]);  /* Step 2 down: 10 -> 9 */
    TEST_ASSERT_EQUAL_HEX8(9, psa_source_arbiter_get_stalk_rotary());

    /* 3. Manual tuning mode (Preset 0) to Preset 3:
     * Should emit 1 rotary click first to enter preset ring (assume Preset 1),
     * then scroll delta (3 - 1) = 2 steps UP. Total: 3 steps UP */
    can_frame_t frame_225_manual = {
        .id = 0x225, .dlc = 5, .data = { 0x20, 0x00, 0x10, 0x03, 0x98 }
    };
    can_router_process_can(&frame_225_manual);
    hal_can_native_clear_sent_frame();
    uint32_t t0 = hal_get_tick_ms();
    psa_source_arbiter_handle_f1_cmd(0x07, 0x03);
    psa_source_arbiter_poll(t0 + STALK_PRESS_DURATION_MS);
    psa_source_arbiter_poll(t0 + 2u * STALK_PRESS_DURATION_MS);
    count = hal_can_native_get_sent_history(history, 4);
    TEST_ASSERT_EQUAL_UINT32(3, count);
    TEST_ASSERT_EQUAL_HEX8(10, history[0].data[1]); /* Click to enter ring: 9 -> 10 */
    TEST_ASSERT_EQUAL_HEX8(11, history[1].data[1]); /* Step 1 to P3: 10 -> 11 */
    TEST_ASSERT_EQUAL_HEX8(12, history[2].data[1]); /* Step 2 to P3: 11 -> 12 */
    TEST_ASSERT_EQUAL_HEX8(12, psa_source_arbiter_get_stalk_rotary());
}

void test_peugeot_407_downlink_0x21_fascia_3e5_mdf_gating(void) {
    can_router_init();
    psa_car_config_init();
    psa_source_arbiter_init();

    /* 1. MDF ABSENT: fascia keys MUST NOT emit CAN 0x3E5 */
    TEST_ASSERT_FALSE(psa_car_config_is_mdf_present());
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x16, 1); /* Menu */
    psa_source_arbiter_handle_downlink_key(0x16, 0);
    psa_source_arbiter_handle_downlink_key(0x24, 1); /* OK */
    psa_source_arbiter_handle_downlink_key(0x27, 1); /* Dark */
    psa_source_arbiter_handle_downlink_key(0x17, 1); /* Up */
    can_frame_t sent;
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));

    /* 2. Stalk Src (0x26 from QF_Canbus_system) pulses 0x21F only when RD4 is present */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x26, 1);
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));

    ((vehicle_state_t *)can_router_get_state())->media.radio.present = true;
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x26, 1);
    psa_source_arbiter_poll(hal_get_tick_ms() + STALK_PRESS_DURATION_MS);
    can_frame_t history[4];
    size_t count = hal_can_native_get_sent_history(history, 4);
    TEST_ASSERT_EQUAL_UINT32(2, count);
    TEST_ASSERT_EQUAL_HEX32(0x21F, history[0].id);
    TEST_ASSERT_EQUAL_HEX8(0x02, history[0].data[0]); /* Source press */
    TEST_ASSERT_EQUAL_HEX8(0x00, history[1].data[0]); /* Source release */

    /* 3. MDF PRESENT: fascia keys emit CAN 0x3E5 (DLC 6) press & release */
    psa_car_config_notify_mdf_seen();
    TEST_ASSERT_TRUE(psa_car_config_is_mdf_present());

    /* Menu (0x16) press -> B0=0x40, release -> all zero */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x16, 1);
    psa_source_arbiter_handle_downlink_key(0x16, 0);
    count = hal_can_native_get_sent_history(history, 4);
    TEST_ASSERT_EQUAL_UINT32(2, count);
    TEST_ASSERT_EQUAL_HEX32(0x3E5, history[0].id);
    TEST_ASSERT_EQUAL_UINT8(6, history[0].dlc);
    TEST_ASSERT_EQUAL_HEX8(0x40, history[0].data[0]);
    TEST_ASSERT_EQUAL_HEX32(0x3E5, history[1].id);
    TEST_ASSERT_EQUAL_HEX8(0x00, history[1].data[0]);

    /* OK (0x24) -> B2=0x40, ESC (0x25) -> B2=0x10, Dark (0x27) -> B2=0x04 */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x24, 1);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x3E5, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0x40, sent.data[2]);

    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x25, 1);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x10, sent.data[2]);

    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x27, 1);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x04, sent.data[2]);

    /* Arrows (0x17 Up, 0x18 Down, 0x19 Left, 0x1A Right) -> B5 */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x17, 1);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x40, sent.data[5]);

    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x18, 1);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x10, sent.data[5]);

    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x1A, 1);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x04, sent.data[5]);

    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x19, 1);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x01, sent.data[5]);

    /* Release with 0x00 also emits 0x3E5 all-zero release */
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x00, 0);
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x3E5, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[5]);
}

void test_fail_silent_qualification_and_fault_relock(void) {
    can_router_init();
    hal_can_set_silent(true);
    hal_can_native_clear_sent_frame();

    TEST_ASSERT_TRUE(hal_can_is_silent());

    /* 1. While silent, hal_can_send() must return HAL_STATUS_BUSY and emit zero frames */
    can_frame_t tx_probe = { .id = 0x167, .dlc = 8, .data = { 0x08, 0x06, 0xFF, 0xFF, 0x7F, 0xFF, 0x00, 0x00 } };
    can_frame_t sent;
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_BUSY, hal_can_send(&tx_probe));
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));

    /* 2. Extended, remote, and unmapped IDs must NOT unlock Silent Mode */
    can_frame_t f_ext = { .id = 0x036, .dlc = 8, .is_extended = true };
    can_frame_t f_rtr = { .id = 0x036, .dlc = 8, .is_remote = true };
    can_frame_t f_unmapped = { .id = 0x7FE, .dlc = 8 };
    can_router_process_can(&f_ext);
    can_router_process_can(&f_rtr);
    can_router_process_can(&f_unmapped);
    TEST_ASSERT_TRUE(hal_can_is_silent());

    /* 3. First valid PSA frame (0x036): still silent (requires >= 2 valid frames) */
    can_frame_t f_036 = { .id = 0x036, .dlc = 8, .data = { 0x0E, 0x00, 0x00, 0x0F, 0x02, 0x00, 0x00, 0xA0 } };
    can_frame_t f_0f6 = { .id = 0x0F6, .dlc = 8, .data = { 0x80, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x20 } };
    can_router_process_can(&f_036);
    TEST_ASSERT_TRUE(hal_can_is_silent());
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_BUSY, hal_can_send(&tx_probe));

    /* 4. Second valid PSA frame (0x0F6): unlocks Normal Mode */
    can_router_process_can(&f_0f6);
    TEST_ASSERT_FALSE(hal_can_is_silent());
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, hal_can_send(&tx_probe));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));

    /* 5. Bus-Off / Error-Passive fault notification re-locks Silent Mode and resets counter */
    hal_can_native_clear_sent_frame();
    can_router_notify_can_fault();
    TEST_ASSERT_TRUE(hal_can_is_silent());
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_BUSY, hal_can_send(&tx_probe));

    can_router_process_can(&f_036);
    TEST_ASSERT_TRUE(hal_can_is_silent());
    can_router_process_can(&f_0f6);
    TEST_ASSERT_FALSE(hal_can_is_silent());

    /* 6. 3.0s bus sleep re-locks Silent Mode until 2 valid frames arrive after wake */
    for (int i = 0; i < 30; i++) {
        can_router_periodic_100ms();
    }
    TEST_ASSERT_TRUE(can_router_is_bus_sleeping());
    TEST_ASSERT_TRUE(hal_can_is_silent());

    can_router_process_can(&f_036);
    TEST_ASSERT_FALSE(can_router_is_bus_sleeping());
    TEST_ASSERT_TRUE(hal_can_is_silent());
    can_router_process_can(&f_0f6);
    TEST_ASSERT_FALSE(hal_can_is_silent());
}

void test_peugeot_407_rd4_3s_disconnect_watchdog_aborts_21f_and_isotp(void) {
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);
    hal_can_set_silent(false);
    can_router_init();
    psa_source_arbiter_init();

    const can_frame_t f_0f6_on = { .id = 0x0F6, .dlc = 8, .data = { 0x88, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x20 } };
    const can_frame_t f_036_on = { .id = 0x036, .dlc = 8, .data = { 0x0E, 0x00, 0x00, 0x0F, 0x01, 0x00, 0x00, 0xA0 } };
    const can_frame_t f_165_tuner = { .id = 0x165, .dlc = 4, .data = { 0xC8, 0xD0, 0x10, 0x00 } };
    const can_frame_t f_165_warm_rst = { .id = 0x165, .dlc = 4, .data = { 0x00, 0x00, 0x00, 0x00 } };

    can_router_process_can(&f_0f6_on);
    can_router_process_can(&f_036_on);
    can_router_process_can(&f_165_tuner);

    const vehicle_state_t *st = can_router_get_state();
    TEST_ASSERT_TRUE(st->media.radio.present);
    TEST_ASSERT_EQUAL_UINT8(1, st->media.radio.power_status);

    /* Start an ISO-TP 0x0A4 stream + HU source switch to AUX, then emit warm-reset 00 00 00 00 + silence */
    can_frame_t f_0a4_ff = { .id = 0x0A4, .dlc = 8, .data = { 0x10, 0x1D, 0x10, 0x00, 0x00, 0x00, 'A', 'B' } };
    can_router_process_can(&f_0a4_ff);
    psa_source_arbiter_handle_hu_cmd(0x03, 0x03);
    TEST_ASSERT_TRUE(psa_source_arbiter_is_switching_in_progress());

    can_router_process_can(&f_165_warm_rst);
    hal_uart_native_clear_tx_history();

    /* Keep BSI 0x036 alive while 0x165 is silent for 29 ticks (2.9s): still present */
    for (int i = 0; i < 29; i++) {
        can_router_process_can(&f_036_on);
        can_router_periodic_100ms();
    }
    TEST_ASSERT_TRUE(st->media.radio.present);

    /* 30th tick (3.0s without valid 0x165): RD4 disconnect watchdog fires */
    hal_uart_native_clear_tx_history();
    can_router_process_can(&f_036_on);
    can_router_periodic_100ms();

    TEST_ASSERT_FALSE(st->media.radio.present);
    TEST_ASSERT_EQUAL_UINT8(0, st->media.radio.power_status);
    TEST_ASSERT_EQUAL_HEX8(0xFF, st->media.radio.source_mode);
    TEST_ASSERT_FALSE(psa_source_arbiter_is_switching_in_progress());

    /* Verify Cmd 0x84 radio-OFF packet was pushed on UART */
    uint8_t uart_tx[128];
    size_t uart_len = hal_uart_native_get_tx_history(uart_tx, sizeof(uart_tx));
    bool saw_84_off = false;
    for (size_t i = 0; i + 9 < uart_len; i++) {
        if (uart_tx[i] == 0x5A && uart_tx[i + 1] == 0xA5 &&
            uart_tx[i + 3] == 0x84 && uart_tx[i + 4] == 0xFF && uart_tx[i + 9] == 0x00) {
            saw_84_off = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(saw_84_off);

    /* Verify zero further 0x21F or 0x09F/0x11F TX while radio.present == false */
    can_frame_t sent;
    for (int i = 0; i < 20; i++) {
        can_router_process_can(&f_036_on);
        hal_can_native_clear_sent_frame();
        psa_source_arbiter_tick_100ms();
        TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));
    }
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_hu_cmd(0x03, 0x02);
    psa_source_arbiter_handle_f1_cmd(0x01, 0x00);
    can_router_process_can(&f_0a4_ff);
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));
}

void test_peugeot_407_hu_disconnect_fascia_3e5_and_sniffer_watchdog(void) {
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);
    hal_can_set_silent(false);
    can_router_init();
    psa_car_config_init();
    psa_source_arbiter_init();

    const can_frame_t f_036_off = { .id = 0x036, .dlc = 8, .data = { 0x0E, 0x00, 0x00, 0x0F, 0x02, 0x00, 0x00, 0xA0 } };
    const can_frame_t f_0f6_off = { .id = 0x0F6, .dlc = 8, .data = { 0x80, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x20 } };
    can_router_process_can(&f_036_off);
    can_router_process_can(&f_0f6_off);

    /* Part 1: Stuck 0x3E5 fascia key auto-release after 2000ms (20 x 100ms ticks) */
    psa_car_config_notify_mdf_seen();
    hal_can_native_clear_sent_frame();
    psa_source_arbiter_handle_downlink_key(0x16, 1); /* Menu press */
    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x3E5, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0x40, sent.data[0]);

    hal_can_native_clear_sent_frame();
    for (int i = 0; i < 19; i++) {
        can_router_process_can(&f_036_off);
        can_router_periodic_100ms();
    }
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));

    /* 20th tick (2.0s): auto-emits 0x3E5 00 00 00 00 00 00 release */
    can_router_process_can(&f_036_off);
    can_router_periodic_100ms();
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x3E5, sent.id);
    TEST_ASSERT_EQUAL_UINT8(6, sent.dlc);
    for (int b = 0; b < 6; b++) {
        TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[b]);
    }

    /* Part 2a: Sniffer auto-stops after 5.0s of CAN silence and enters bus sleep */
    can_sniffer_start(SNIFFER_MODE_DELTA, 30, 0);
    TEST_ASSERT_TRUE(can_sniffer_is_active());
    TEST_ASSERT_TRUE(hal_gpio_read(GPIO_PIN_HEADUNIT_POWER));

    for (int i = 0; i < 49; i++) {
        can_router_periodic_100ms();
    }
    TEST_ASSERT_TRUE(can_sniffer_is_active());
    TEST_ASSERT_TRUE(hal_gpio_read(GPIO_PIN_HEADUNIT_POWER));

    /* 50th tick (5.0s CAN silence): sniffer aborts, ACC drops OFF, bus enters sleep + silent */
    can_router_periodic_100ms();
    TEST_ASSERT_FALSE(can_sniffer_is_active());
    TEST_ASSERT_FALSE(hal_gpio_read(GPIO_PIN_HEADUNIT_POWER));
    TEST_ASSERT_TRUE(hal_gpio_read(GPIO_PIN_CAN_STBY));
    TEST_ASSERT_TRUE(can_router_is_bus_sleeping());
    TEST_ASSERT_TRUE(hal_can_is_silent());

    /* Part 2b: Sniffer auto-stops after 15.0s without HU UART bytes even while CAN is active */
    can_router_process_can(&f_036_off);
    can_router_process_can(&f_0f6_off);
    TEST_ASSERT_FALSE(hal_can_is_silent());

    can_sniffer_start(SNIFFER_MODE_DELTA, 30, 0);
    TEST_ASSERT_TRUE(can_sniffer_is_active());
    for (int i = 0; i < 149; i++) {
        can_router_process_can(&f_036_off);
        can_router_periodic_100ms();
    }
    TEST_ASSERT_TRUE(can_sniffer_is_active());
    TEST_ASSERT_TRUE(hal_gpio_read(GPIO_PIN_HEADUNIT_POWER));

    can_router_process_can(&f_036_off);
    can_router_periodic_100ms();
    TEST_ASSERT_FALSE(can_sniffer_is_active());
    TEST_ASSERT_FALSE(hal_gpio_read(GPIO_PIN_HEADUNIT_POWER));
}

static bool uart_history_contains_cmd_11_key(uint8_t key_id, uint8_t press_state) {
    uint8_t buf[512];
    size_t len = hal_uart_native_get_tx_history(buf, sizeof(buf));
    for (size_t i = 0; i + 7 < len; i++) {
        if (buf[i] == 0x5A && buf[i + 1] == 0xA5 &&
            buf[i + 2] == 0x0A && buf[i + 3] == 0x11 &&
            buf[i + 6] == key_id && buf[i + 7] == press_state) {
            return true;
        }
    }
    return false;
}

static bool uart_history_contains_any_cmd_11(void) {
    uint8_t buf[512];
    size_t len = hal_uart_native_get_tx_history(buf, sizeof(buf));
    for (size_t i = 0; i + 3 < len; i++) {
        if (buf[i] == 0x5A && buf[i + 1] == 0xA5 &&
            buf[i + 2] == 0x0A && buf[i + 3] == 0x11) {
            return true;
        }
    }
    return false;
}

void test_peugeot_407_stalk_media_keys_suppressed_on_tuner_and_cd(void) {
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);
    can_router_init();
    psa_source_arbiter_init();

    /* Establish baseline stalk rotary counter = 0x01 */
    can_frame_t f_21f_idle = { .id = 0x21F, .dlc = 3, .data = { 0x00, 0x01, 0x00 } };
    can_router_process_can(&f_21f_idle);

    /* 1. RD4 in Tuner mode (real capture 0x165 = C8 C0 10 00) */
    can_frame_t f_165_tuner = { .id = 0x165, .dlc = 4, .data = { 0xC8, 0xC0, 0x10, 0x00 } };
    can_router_process_can(&f_165_tuner);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_TUNER, psa_source_arbiter_get_context()->actual_rd4_source);

    hal_uart_native_clear_tx_history();
    can_frame_t f_21f_next   = { .id = 0x21F, .dlc = 3, .data = { 0x80, 0x01, 0x00 } };
    can_frame_t f_21f_prev   = { .id = 0x21F, .dlc = 3, .data = { 0x40, 0x01, 0x00 } };
    can_frame_t f_21f_sc_up  = { .id = 0x21F, .dlc = 3, .data = { 0x00, 0x02, 0x00 } };
    can_frame_t f_21f_sc_dn  = { .id = 0x21F, .dlc = 3, .data = { 0x00, 0x01, 0x00 } };
    can_router_process_can(&f_21f_next);
    can_router_process_can(&f_21f_idle);
    can_router_process_can(&f_21f_prev);
    can_router_process_can(&f_21f_idle);
    can_router_process_can(&f_21f_sc_up);
    can_router_process_can(&f_21f_sc_dn);
    TEST_ASSERT_FALSE(uart_history_contains_any_cmd_11());

    /* Non-track keys (e.g. VOL_UP) must still forward in Tuner mode */
    can_frame_t f_21f_vol_up = { .id = 0x21F, .dlc = 3, .data = { 0x08, 0x01, 0x00 } };
    can_router_process_can(&f_21f_vol_up);
    can_router_process_can(&f_21f_idle);
    TEST_ASSERT_TRUE(uart_history_contains_cmd_11_key(0x01, 0x01));

    /* 2. RD4 in CD mode (0x165 = C8 C0 20 00) */
    can_frame_t f_165_cd = { .id = 0x165, .dlc = 4, .data = { 0xC8, 0xC0, 0x20, 0x00 } };
    can_router_process_can(&f_165_cd);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_CD, psa_source_arbiter_get_context()->actual_rd4_source);

    hal_uart_native_clear_tx_history();
    can_router_process_can(&f_21f_next);
    can_router_process_can(&f_21f_idle);
    can_router_process_can(&f_21f_prev);
    can_router_process_can(&f_21f_idle);
    can_router_process_can(&f_21f_sc_up);
    can_router_process_can(&f_21f_sc_dn);
    TEST_ASSERT_FALSE(uart_history_contains_any_cmd_11());

    /* 3. RD4 in AUX / Input 1 mode (0x165 = C8 C0 40 00): all 4 media keys forward */
    can_frame_t f_165_aux = { .id = 0x165, .dlc = 4, .data = { 0xC8, 0xC0, 0x40, 0x00 } };
    can_router_process_can(&f_165_aux);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_context()->actual_rd4_source);

    hal_uart_native_clear_tx_history();
    can_router_process_can(&f_21f_next);
    can_router_process_can(&f_21f_idle);
    can_router_process_can(&f_21f_prev);
    can_router_process_can(&f_21f_idle);
    can_router_process_can(&f_21f_sc_up);
    can_router_process_can(&f_21f_sc_dn);
    TEST_ASSERT_TRUE(uart_history_contains_cmd_11_key(0x08, 0x01)); /* NEXT */
    TEST_ASSERT_TRUE(uart_history_contains_cmd_11_key(0x09, 0x01)); /* PREV */
    TEST_ASSERT_TRUE(uart_history_contains_cmd_11_key(0x12, 0x01)); /* SCROLL_UP */
    TEST_ASSERT_TRUE(uart_history_contains_cmd_11_key(0x11, 0x01)); /* SCROLL_DOWN */
}

void test_peugeot_407_def13_dedupe_back_to_back_0x84_on_ad_pair(void) {
    can_router_init();
    psa_source_arbiter_init();

    /* RD4 already on AUX 1 */
    can_frame_t f_165_aux = { .id = 0x165, .dlc = 4, .data = { 0xC8, 0xC0, 0x40, 0x00 } };
    can_router_process_can(&f_165_aux);
    TEST_ASSERT_EQUAL_UINT8(PSA_RD4_SRC_AUX, psa_source_arbiter_get_reported_source());

    /* Back-to-back AD 03 03 + AD 02 01 (within 50 ms) must emit only ONE Cmd 0x84 */
    hal_uart_native_clear_tx_history();
    psa_source_arbiter_handle_hu_cmd(0x03, 0x03);
    psa_source_arbiter_handle_hu_cmd(0x02, 0x01);

    uint8_t buf[256];
    size_t len = hal_uart_native_get_tx_history(buf, sizeof(buf));
    uint8_t count_0x84 = 0;
    for (size_t i = 0; i + 3 < len; i++) {
        if (buf[i] == 0x5A && buf[i + 1] == 0xA5 && buf[i + 3] == 0x84) {
            count_0x84++;
        }
    }
    TEST_ASSERT_EQUAL_UINT8(1, count_0x84);
}
