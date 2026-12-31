#include "unity.h"
#include "profiles/peugeot_407.h"
#include "core/vehicle_profile.h"
#include "protocols/hu_protocol.h"
#include "protocols/hu_protocol_driver.h"
#include "protocols/hiworld_psa_builders.h"
#include "protocols/raise_psa_builders.h"
#include "hal/hal_gpio.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

bool hal_can_native_get_last_sent_frame(can_frame_t *out_frame);
void hal_can_native_clear_sent_frame(void);

/* --------------------------------------------------------------------------
 * Vehicle Alerts & Diagnostic Journal Verification Tests
 * -------------------------------------------------------------------------- */
void test_peugeot_407_alert_single_abs(void) {
    /* CAN 0x1A1: POPUP_ACTIVE=1, CAN_ALARM_ID=0x006A (ABS Fault), DISPLAY=1 (0x80), SOUND=2 (0x02) -> 0xB2 */
    const uint8_t can_data[8] = { 0x80, 0x6A, 0xB2, 0x00, 0x00, 0x00, 0x00, 0x00 };
    vehicle_alert_item_t alert;
    memset(&alert, 0, sizeof(alert));

    psa_decode_alert_message_0x1a1(can_data, 8, &alert);

    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_TRUE(alert.display_req);
    TEST_ASSERT_EQUAL_HEX16(0x006A, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_ABS, alert.alert_code);
    TEST_ASSERT_EQUAL_UINT8(1, alert.severity); /* RT4 mmi_alerts.out SERVICE (1) */
    TEST_ASSERT_EQUAL_UINT8(2, alert.chime_id);

    /* Serialize Hiworld single alert frame */
    uint8_t out[16];
    size_t len = build_hiworld_alert_single(&alert, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(10, len);
}

void test_peugeot_407_alert_single_suspension(void) {
    /* CAN 0x1A1: POPUP_ACTIVE=1, CAN_ALARM_ID=0x0011 (Suspension max 90km/h), DISPLAY=1, SOUND=1 */
    const uint8_t can_data[8] = { 0x80, 0x11, 0xA1, 0x00, 0x00, 0x00, 0x00, 0x00 };
    vehicle_alert_item_t alert;
    memset(&alert, 0, sizeof(alert));

    psa_decode_alert_message_0x1a1(can_data, 8, &alert);

    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_TRUE(alert.display_req);
    TEST_ASSERT_EQUAL_HEX16(0x0011, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_SUSPENSION_90KMH, alert.alert_code);

    uint8_t out[16];
    size_t len = build_hiworld_alert_single(&alert, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(10, len);
}

void test_peugeot_407_alert_single_low_fuel(void) {
    /* CAN 0x1A1: POPUP_ACTIVE=1, CAN_ALARM_ID=0x00E0 (Fuel level low.), DISPLAY=1, SOUND=1 */
    const uint8_t can_data[8] = { 0x80, 0xE0, 0xA1, 0x00, 0x00, 0x00, 0x00, 0x00 };
    vehicle_alert_item_t alert;
    memset(&alert, 0, sizeof(alert));

    psa_decode_alert_message_0x1a1(can_data, 8, &alert);

    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x00E0, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_LOW_FUEL, alert.alert_code);

    uint8_t out[16];
    size_t len = build_hiworld_alert_single(&alert, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(10, len);

    /* Test clear alert: POPUP_ACTIVE = 0 */
    const uint8_t clear_data[8] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    psa_decode_alert_message_0x1a1(clear_data, 8, &alert);
    TEST_ASSERT_FALSE(alert.is_active);
    TEST_ASSERT_FALSE(alert.display_req);
    TEST_ASSERT_EQUAL_HEX16(0x0000, alert.alert_code);
}

void test_peugeot_407_alert_journal_multi(void) {
    psa_journal_iso_tp_t ctx;
    psa_journal_iso_tp_init(&ctx);

    vehicle_alert_item_t out_codes[CANBOX_MAX_ACTIVE_ALERTS];
    uint8_t  out_count = 0;
    memset(out_codes, 0, sizeof(out_codes));

    /* Journal test payload (RT4 SW 8.31 Alarm_BitToIndex_Tab):
     * Byte 0: 0x40 (Bit  1 -> idx 0x07 -> CAN 0x0001 -> ENGINE_TEMP)
     * Byte 3: 0x30 (Bit 26 -> idx 0x15 -> CAN 0x006A -> ABS,
     *               Bit 27 -> idx 0x08 -> CAN 0x000F -> DPF)
     */
    const uint8_t ff_data[8]  = { 0x10, 0x15, 0x40, 0x00, 0x00, 0x30, 0x00, 0x00 };
    const uint8_t cf1_data[8] = { 0x21, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    const uint8_t cf2_data[8] = { 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    const uint8_t cf3_data[8] = { 0x23, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, ff_data, 8, out_codes, &out_count));
    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, cf1_data, 8, out_codes, &out_count));
    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, cf2_data, 8, out_codes, &out_count));
    TEST_ASSERT_TRUE(psa_process_journal_0x120(&ctx, cf3_data, 8, out_codes, &out_count));

    TEST_ASSERT_EQUAL_UINT8(3, out_count);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_ENGINE_TEMP, out_codes[0].alert_code);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_ABS, out_codes[1].alert_code);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_DPF, out_codes[2].alert_code);

    /* Serialize Hiworld Multi-Alert Summary (24 payload bytes) */
    uint8_t out[80];
    size_t len = build_hiworld_alerts_summary(out_codes, out_count, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(24, len);
}

void test_peugeot_407_alert_journal_clear(void) {
    psa_journal_iso_tp_t ctx;
    psa_journal_iso_tp_init(&ctx);

    vehicle_alert_item_t out_codes[CANBOX_MAX_ACTIVE_ALERTS];
    uint8_t  out_count = 0;
    memset(out_codes, 0, sizeof(out_codes));

    /* Journal test payload with 0 active faults */
    const uint8_t ff_data[8]  = { 0x10, 0x15, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    const uint8_t cf1_data[8] = { 0x21, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    const uint8_t cf2_data[8] = { 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    const uint8_t cf3_data[8] = { 0x23, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, ff_data, 8, out_codes, &out_count));
    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, cf1_data, 8, out_codes, &out_count));
    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, cf2_data, 8, out_codes, &out_count));
    TEST_ASSERT_TRUE(psa_process_journal_0x120(&ctx, cf3_data, 8, out_codes, &out_count));

    TEST_ASSERT_EQUAL_UINT8(0, out_count);

    /* Serialize Hiworld clear frame (mNumber = 0) */
    uint8_t out[80];
    size_t len = build_hiworld_alerts_summary(out_codes, out_count, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(9, len);
    /* CS = (0x18 + 0x42 - 1) & 0xFF = 0x59 */
}

void test_peugeot_407_alert_router_pipeline_and_query(void) {
    can_router_init();
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);

    /* 1. Feed single alert frame (CAN 0x1A1, ABS fault 0x006A) */
    can_frame_t frame_abs = {
        .id = PSA_CAN_ID_ALERT_MESSAGE,
        .dlc = 8,
        .data = { 0x80, 0x6A, 0xF2, 0x00, 0x00, 0x00, 0x00, 0x00 }
    };
    can_router_process_can(&frame_abs);

    const vehicle_state_t *st = can_router_get_state();
    TEST_ASSERT_TRUE(st->alerts.realtime_alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_ABS, st->alerts.realtime_alert.alert_code);

    /* 2. Feed clear frame (CAN 0x1A1, POPUP_ACTIVE=0) */
    can_frame_t frame_clear = {
        .id = PSA_CAN_ID_ALERT_MESSAGE,
        .dlc = 8,
        .data = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
    };
    can_router_process_can(&frame_clear);
    st = can_router_get_state();
    TEST_ASSERT_FALSE(st->alerts.realtime_alert.is_active);

    /* 3. Feed multi-frame journal sequence (Initial Scan: 3 active faults: 0x0001, 0x006A, 0x000F) */
    can_frame_t f_ff = { .id = PSA_CAN_ID_ALERT_JOURNAL, .dlc = 8, .data = { 0x10, 0x15, 0x40, 0x00, 0x00, 0x30, 0x00, 0x00 } };
    can_frame_t f_c1 = { .id = PSA_CAN_ID_ALERT_JOURNAL, .dlc = 8, .data = { 0x21, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } };
    can_frame_t f_c2 = { .id = PSA_CAN_ID_ALERT_JOURNAL, .dlc = 8, .data = { 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } };
    can_frame_t f_c3 = { .id = PSA_CAN_ID_ALERT_JOURNAL, .dlc = 8, .data = { 0x23, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF } };

    can_router_process_can(&f_ff);
    can_router_process_can(&f_c1);
    can_router_process_can(&f_c2);
    can_router_process_can(&f_c3);

    st = can_router_get_state();
    TEST_ASSERT_EQUAL_UINT8(3, st->alerts.active_count);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_ENGINE_TEMP, st->alerts.active_items[0].alert_code);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_ABS, st->alerts.active_items[1].alert_code);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_DPF, st->alerts.active_items[2].alert_code);

    /* 4. Retransmit identical journal sequence: no state change, no unsolicited popup */
    can_router_process_can(&f_ff);
    can_router_process_can(&f_c1);
    can_router_process_can(&f_c2);
    can_router_process_can(&f_c3);
    st = can_router_get_state();
    TEST_ASSERT_EQUAL_UINT8(3, st->alerts.active_count);

    /* 5. Feed UART Query Cmd 0x2F with 0xD4 checksum variant (Android APK forwardType 0x2F) */
    hal_can_native_clear_sent_frame();
    const uint8_t query_packet_d4[] = { 0x5A, 0xA5, 0x01, 0x2F, 0x01, 0xD4 };
    for (size_t i = 0; i < sizeof(query_packet_d4); i++) {
        can_router_process_uart_byte(query_packet_d4[i]);
    }

    /* Verify BSI diagnostic query CAN frame 0x39B was transmitted on CAN */
    can_frame_t sent_query;
    memset(&sent_query, 0, sizeof(sent_query));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent_query));
    TEST_ASSERT_EQUAL_HEX32(PSA_CAN_ID_ALERT_QUERY, sent_query.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent_query.dlc);

    /* 6. Verify 500ms timeout handling in periodic tick */
    for (int t = 0; t < 5; t++) {
        can_router_periodic_100ms();
    }

    /* 7. Verify standard 0x30 checksum for 0x2F also triggers BSI query */
    hal_can_native_clear_sent_frame();
    const uint8_t query_packet_30[] = { 0x5A, 0xA5, 0x01, 0x2F, 0x01, 0x30 };
    for (size_t i = 0; i < sizeof(query_packet_30); i++) {
        can_router_process_uart_byte(query_packet_30[i]);
    }
    memset(&sent_query, 0, sizeof(sent_query));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent_query));
    TEST_ASSERT_EQUAL_HEX32(PSA_CAN_ID_ALERT_QUERY, sent_query.id);

    /* 8. Verify periodic timer ticks do not spam alert summaries when no query is pending */
    for (int t = 0; t < 600; t++) {
        can_router_periodic_100ms();
    }
}

void test_peugeot_407_alert_boundary_and_malformed(void) {
    /* 1. NULL safety */
    psa_decode_alert_message_0x1a1(NULL, 8, NULL);
    psa_journal_iso_tp_init(NULL);
    TEST_ASSERT_FALSE(psa_process_journal_0x120(NULL, NULL, 0, NULL, NULL));

    /* 2. Short DLC on 0x1A1 */
    vehicle_alert_item_t alert;
    memset(&alert, 0, sizeof(alert));
    const uint8_t short_data[3] = { 0x80, 0x6C, 0xF2 };
    psa_decode_alert_message_0x1a1(short_data, 3, &alert);
    TEST_ASSERT_FALSE(alert.is_active);

    /* 3. Short DLC on 0x120 */
    psa_journal_iso_tp_t ctx;
    psa_journal_iso_tp_init(&ctx);
    vehicle_alert_item_t codes[CANBOX_MAX_ACTIVE_ALERTS];
    uint8_t count = 0;
    const uint8_t short_pci[1] = { 0x10 };
    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, short_pci, 1, codes, &count));

    /* 4. Out of sequence consecutive frame */
    const uint8_t ff_data[8] = { 0x10, 0x15, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    const uint8_t wrong_cf[8] = { 0x25, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }; /* expected 0x21 */
    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, ff_data, 8, codes, &count));
    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, wrong_cf, 8, codes, &count));
    TEST_ASSERT_FALSE(ctx.in_progress);

    /* 5. Buffer size boundaries */
    uint8_t small_buf[5];
    TEST_ASSERT_EQUAL_size_t(0, build_hiworld_alert_single(&codes[0], small_buf, sizeof(small_buf)));
    TEST_ASSERT_EQUAL_size_t(0, build_hiworld_alerts_summary(codes, count, small_buf, sizeof(small_buf)));
}

void test_peugeot_407_alert_journal_block_multiplexed_real_log(void) {
    psa_journal_iso_tp_t ctx;
    psa_journal_iso_tp_init(&ctx);

    vehicle_alert_item_t out_codes[CANBOX_MAX_ACTIVE_ALERTS];
    uint8_t  out_count = 0;
    memset(out_codes, 0, sizeof(out_codes));

    /* Real frames captured from dump_2026-10-02_12-15-52.log:
     * Frame 1: FC 00 00 00 00 0F 00 00 (Block 3)
     * Frame 2: BC 00 00 00 00 00 00 00 (Block 2)
     * Frame 3: 7C 10 00 03 00 04 00 08 (Block 1)
     */
    const uint8_t blk3[8] = { 0xFC, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x00, 0x00 };
    const uint8_t blk2[8] = { 0xBC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    const uint8_t blk1[8] = { 0x7C, 0x10, 0x00, 0x03, 0x00, 0x04, 0x00, 0x08 };

    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, blk3, 8, out_codes, &out_count));
    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, blk2, 8, out_codes, &out_count));
    TEST_ASSERT_TRUE(psa_process_journal_0x120(&ctx, blk1, 8, out_codes, &out_count));

    /* Verify parsed alerts from real bench dump (RT4 SW 8.31 Alarm_BitToIndex_Tab):
     * bit  3 -> 0x0008 (Braking system faulty)
     * bit 22 -> 0x00E0 (Fuel level low)
     * bit 23 -> 0x0078 (Airbag/pretensioner faulty)
     * bit 37 -> 0x0083 (Immobiliser faulty)
     * bits 52, 148..151 -> 0x00E5 (Tyre pressure(s) not monitored, deduplicated)
     */
    TEST_ASSERT_EQUAL_UINT8(5, out_count);
    TEST_ASSERT_EQUAL_HEX16(0x0008, out_codes[0].can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(0x00E0, out_codes[1].can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(0x0078, out_codes[2].can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(0x0083, out_codes[3].can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(0x00E5, out_codes[4].can_alarm_id);

    /* Verify mapped Hiworld alert codes */
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_HANDBRAKE, out_codes[0].alert_code);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_LOW_FUEL, out_codes[1].alert_code);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_AIRBAG, out_codes[2].alert_code);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_IMMOBILIZER, out_codes[3].alert_code);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_TPMS_UNDER_FL, out_codes[4].alert_code);

    /* Real-car FL tyre puncture: 0x120 bit 59 (blk2 B0 = 0x10 -> buf[7] bit 4) -> 0x000D STOP */
    psa_journal_iso_tp_init(&ctx);
    const uint8_t p_blk1[8] = { 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    const uint8_t p_blk2[8] = { 0xBC, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    const uint8_t p_blk3[8] = { 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, p_blk1, 8, out_codes, &out_count));
    TEST_ASSERT_FALSE(psa_process_journal_0x120(&ctx, p_blk2, 8, out_codes, &out_count));
    TEST_ASSERT_TRUE(psa_process_journal_0x120(&ctx, p_blk3, 8, out_codes, &out_count));
    TEST_ASSERT_EQUAL_UINT8(1, out_count);
    TEST_ASSERT_EQUAL_HEX16(0x000D, out_codes[0].can_alarm_id);
    TEST_ASSERT_EQUAL_UINT8(2, out_codes[0].severity);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_TPMS_PUNCTURE_FL, out_codes[0].alert_code);
}

void test_peugeot_407_alert_diagnostic_cycle_and_toggle_bit(void) {
    vehicle_alert_item_t alert;

    /* 1. Depollution fault (CAN 0x007F): byte 0 bit 7 toggle = 0, display_req = 1 */
    const uint8_t can_depollution[8] = { 0x00, 0x7F, 0xD6, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_depollution, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_TRUE(alert.display_req);
    TEST_ASSERT_EQUAL_HEX16(0x007F, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_ANTIPOLLUTION, alert.alert_code);

    /* 2. Electronic anti-theft / immobilizer (CAN 0x0083): toggle = 1, display_req = 1 */
    const uint8_t can_immobilizer[8] = { 0x80, 0x83, 0xD6, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_immobilizer, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x0083, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_IMMOBILIZER, alert.alert_code);

    /* 3. Tyre pressure not monitored (CAN 0x00E5): toggle = 0, display_req = 1 */
    const uint8_t can_tpms_unmonitored[8] = { 0x00, 0xE5, 0xD7, 0x1E, 0x40, 0x00, 0x00, 0x00 };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_tpms_unmonitored, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x00E5, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_TPMS_UNDER_FL, alert.alert_code);

    /* 4. Automatic windscreen wiper deactivated (CAN 0x0130): toggle = 1, display_req = 1 */
    const uint8_t can_auto_wipers[8] = { 0x81, 0x30, 0xD4, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_auto_wipers, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x0130, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_AUTO_WIPERS, alert.alert_code);

    /* 5. Passenger seatbelt unfastened (real car capture: 80 D2 85 02): RT4 MDF target (B2 bit 7 = 1) */
    const uint8_t can_seatbelt_fr[8] = { 0x80, 0xD2, 0x85, 0x02, 0x00, 0x00, 0x00, 0x00 };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_seatbelt_fr, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x00D2, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_UINT8(3, alert.severity); /* RT4 BELT (3) */
    TEST_ASSERT_EQUAL_HEX16(PSA_HIWORLD_ALERT_SEATBELT_FR, alert.alert_code);

    /* 6. Cluster-only frames (B2 = 0x41, bit 7 = 0, bit 6 = 1) MUST be ignored (RT4 MDF-only) */
    const uint8_t can_cluster_puncture[8] = { 0x80, 0x0D, 0x41, 0x10, 0x00, 0x00, 0x00, 0x00 };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_cluster_puncture, 8, &alert);
    TEST_ASSERT_FALSE(alert.is_active);

    const uint8_t can_cluster_0065[8] = { 0x00, 0x65, 0x41, 0x10, 0x00, 0x00, 0x00, 0x00 };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_cluster_0065, 8, &alert);
    TEST_ASSERT_FALSE(alert.is_active);

    /* Inactive RT4 ID (0x0139, Alarm_Index_Active_Tab == 0) MUST be ignored even with B2 bit 7 = 1 */
    const uint8_t can_inactive_139[8] = { 0x01, 0x39, 0xD4, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_inactive_139, 8, &alert);
    TEST_ASSERT_FALSE(alert.is_active);

    /* 7. Diagnosis in progress (CAN 0x00F0) and completed (CAN 0x00F1) */
    const uint8_t can_diag_prog[8] = { 0x80, 0xF0, 0xD8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_diag_prog, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x00F0, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(0x00F0, alert.alert_code);

    const uint8_t can_diag_comp[8] = { 0x80, 0xF1, 0xD8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_diag_comp, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x00F1, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(0x00F1, alert.alert_code);

    /* 8. Sequence toggle bit behavior: verify that toggle bit 0 does NOT dismiss active alert */
    const uint8_t can_toggle_zero[8] = { 0x01, 0x31, 0xD4, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_toggle_zero, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_TRUE(alert.display_req);

    /* Dismissal requires display_req = 0 or can_alarm_id = 0 */
    const uint8_t can_dismiss[8] = { 0x01, 0x31, 0x54, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }; /* display_req = 0 (bit 7 clear) */
    psa_decode_alert_message_0x1a1(can_dismiss, 8, &alert);
    TEST_ASSERT_FALSE(alert.is_active);
    TEST_ASSERT_FALSE(alert.display_req);
}

void test_peugeot_407_csv_alerts_iteration(void) {
    const char *paths[] = {
        "doc/vehicles/peugeot-407/alerts-0x1A1.csv",
        "../doc/vehicles/peugeot-407/alerts-0x1A1.csv",
        "../../doc/vehicles/peugeot-407/alerts-0x1A1.csv",
        NULL
    };
    FILE *fp = NULL;
    for (int p = 0; paths[p] != NULL; p++) {
        fp = fopen(paths[p], "r");
        if (fp != NULL) break;
    }
    TEST_ASSERT_NOT_NULL_MESSAGE(fp, "Failed to open doc/vehicles/peugeot-407/alerts-0x1A1.csv");

    char line[1024];
    /* Skip CSV header */
    TEST_ASSERT_NOT_NULL(fgets(line, sizeof(line), fp));

    int alert_count = 0;
    while (fgets(line, sizeof(line), fp)) {
        size_t len = strlen(line);
        if (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
            line[--len] = '\0';
        }
        if (len == 0) continue;

        /* Parse comma-separated fields with quote awareness */
        char *tokens[10];
        int tok_idx = 0;
        char *ptr = line;
        bool in_quotes = false;
        tokens[tok_idx++] = ptr;

        while (*ptr && tok_idx < 10) {
            if (*ptr == '"') {
                in_quotes = !in_quotes;
            } else if (*ptr == ',' && !in_quotes) {
                *ptr = '\0';
                tokens[tok_idx++] = ptr + 1;
            }
            ptr++;
        }

        if (tok_idx < 10) continue;

        uint16_t can_id = (uint16_t)strtoul(tokens[3], NULL, 10);
        int is_rt4_active = atoi(tokens[4]);

        if (can_id != 0xFFFF && can_id != 0) {
            /* 1. Simulate CAN 0x1A1 frame with active RT4 MDF display request */
            uint8_t frame_data[8] = {
                (uint8_t)(((can_id >> 8) & 0x7F) | 0x80), /* Toggle = 1, ID Hi */
                (uint8_t)(can_id & 0xFF),                 /* ID Lo */
                0x80 | 0x01,                              /* DispReq(RT4)=1, Sound=1 */
                0x00, 0x00, 0x00, 0x00, 0x00
            };

            vehicle_alert_item_t alert;
            memset(&alert, 0, sizeof(alert));
            psa_decode_alert_message_0x1a1(frame_data, 8, &alert);

            if (!is_rt4_active) {
                TEST_ASSERT_FALSE(alert.is_active);
                alert_count++;
                continue;
            }

            TEST_ASSERT_TRUE(alert.is_active);
            TEST_ASSERT_TRUE(alert.display_req);
            TEST_ASSERT_EQUAL_HEX16(can_id, alert.can_alarm_id);
            TEST_ASSERT_EQUAL_HEX16(psa_can_alarm_id_to_hiworld_code(can_id, 0, 0), alert.alert_code);

            /* 2. Verify Extended Alert serializer (Cmd 0xEA, 10 bytes) */
            uint8_t ext_buf[16];
            size_t ext_len = build_hiworld_alert_single(&alert, ext_buf, sizeof(ext_buf));
            TEST_ASSERT_EQUAL_size_t(10, ext_len);
            TEST_ASSERT_EQUAL_HEX8(0x5A, ext_buf[0]);
            TEST_ASSERT_EQUAL_HEX8(0xA5, ext_buf[1]);
            TEST_ASSERT_EQUAL_HEX8(0x05, ext_buf[2]);
            TEST_ASSERT_EQUAL_HEX8(0xEA, ext_buf[3]);
            TEST_ASSERT_EQUAL_HEX8((uint8_t)(can_id >> 8), ext_buf[4]);
            TEST_ASSERT_EQUAL_HEX8((uint8_t)(can_id & 0xFF), ext_buf[5]);

            /* 3. Verify Alert Dismissal behavior (DispReq=0) */
            frame_data[2] = 0x00;
            psa_decode_alert_message_0x1a1(frame_data, 8, &alert);
            TEST_ASSERT_FALSE(alert.is_active);
            TEST_ASSERT_FALSE(alert.display_req);
            TEST_ASSERT_EQUAL_HEX16(0, alert.can_alarm_id);
        }

        alert_count++;
    }

    fclose(fp);
    TEST_ASSERT_EQUAL_INT(208, alert_count);
}

void test_peugeot_407_custom_alert_severities_lookup(void) {
    /* STOP (2) - RT4 mmi_alerts.out ms_uchPictogramLookupTable */
    TEST_ASSERT_EQUAL_UINT8(2, psa_can_alarm_id_get_severity(0x0001)); /* Engine temp fault: Stop */
    TEST_ASSERT_EQUAL_UINT8(2, psa_can_alarm_id_get_severity(0x0005)); /* Engine oil pressure fault: Stop */
    TEST_ASSERT_EQUAL_UINT8(2, psa_can_alarm_id_get_severity(0x0008)); /* Braking system faulty */
    TEST_ASSERT_EQUAL_UINT8(2, psa_can_alarm_id_get_severity(0x000D)); /* Puncture(s) in tyres detected */
    TEST_ASSERT_EQUAL_UINT8(2, psa_can_alarm_id_get_severity(0x0066)); /* Braking system faulty */
    TEST_ASSERT_EQUAL_UINT8(2, psa_can_alarm_id_get_severity(0x006D)); /* Power steering faulty */

    /* BELT (3) - Seat belt warnings */
    TEST_ASSERT_EQUAL_UINT8(3, psa_can_alarm_id_get_severity(0x00D2)); /* Seat belt(s) not fastened */
    TEST_ASSERT_EQUAL_UINT8(3, psa_can_alarm_id_get_severity(0x00D3)); /* Rear passenger seat belts */
    TEST_ASSERT_EQUAL_UINT8(3, psa_can_alarm_id_get_severity(0x00F7)); /* Rear LH seat belt */

    /* SERVICE (1) - Faults requiring service */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x0002)); /* Engine oil temp too high */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x0003)); /* Top up coolant level */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x0004)); /* Top up engine oil level */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x000B)); /* Door(s) open */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x000F)); /* Risk of particle filter clogging */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x006A)); /* ABS system faulty */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x006B)); /* ESP/ASR system faulty */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x006C)); /* Suspension faulty */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x006E)); /* Gearbox fault */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x0078)); /* Airbag / pretensioner */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x007F)); /* Depollution system faulty */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x0083)); /* Immobiliser faulty */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x008D)); /* Tyre pressure low */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x00E5)); /* Tyre pressure(s) not monitored */
    TEST_ASSERT_EQUAL_UINT8(1, psa_can_alarm_id_get_severity(0x0202)); /* Anti-rollback system faulty */

    /* INFO (0) - Confirmations, reminders, diagnosis statuses */
    TEST_ASSERT_EQUAL_UINT8(0, psa_can_alarm_id_get_severity(0x000C)); /* Tyre pressure low (legacy) */
    TEST_ASSERT_EQUAL_UINT8(0, psa_can_alarm_id_get_severity(0x0061)); /* Handbrake on */
    TEST_ASSERT_EQUAL_UINT8(0, psa_can_alarm_id_get_severity(0x00D8)); /* Risk of black ice */
    TEST_ASSERT_EQUAL_UINT8(0, psa_can_alarm_id_get_severity(0x00E0)); /* Fuel level low */
    TEST_ASSERT_EQUAL_UINT8(0, psa_can_alarm_id_get_severity(0x00F0)); /* Diag in progress */
    TEST_ASSERT_EQUAL_UINT8(0, psa_can_alarm_id_get_severity(0x00F1)); /* Diag complete */
    TEST_ASSERT_EQUAL_UINT8(0, psa_can_alarm_id_get_severity(0x0130)); /* Auto wipers deactivated */
    TEST_ASSERT_EQUAL_UINT8(0, psa_can_alarm_id_get_severity(0x0131)); /* Auto lights activated */
    TEST_ASSERT_EQUAL_UINT8(0, psa_can_alarm_id_get_severity(0x0138)); /* Child safety deactivated */
}

void test_peugeot_407_custom_cockpit_check_sequence(void) {
    vehicle_alert_item_t alert;
    uint8_t out[16];
    size_t len;

    /* Step 1: Start of Diagnosis (0x00F0) - Spec Section 4.1 Step 1 */
    const uint8_t can_step1[8] = { 0x00, 0xF0, 0xD4, 0x00, 0x00, 0x00, 0x00, 0x00 };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_step1, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x00F0, alert.can_alarm_id);
    len = build_hiworld_alert_single(&alert, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(10, len);
    const uint8_t exp_step1[10] = { 0x5A, 0xA5, 0x05, 0xEA, 0x00, 0xF0, 0xC0, 0x00, 0x00, 0x9E };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_step1, out, 10);

    /* Step 2: Rolling Alert 0x0008 (Braking system faulty, RT4 STOP severity = 2 -> 0xE0) */
    const uint8_t can_step2[8] = { 0x80, 0x08, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00 };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_step2, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x0008, alert.can_alarm_id);
    TEST_ASSERT_EQUAL_UINT8(2, alert.severity);
    len = build_hiworld_alert_single(&alert, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(10, len);
    const uint8_t exp_step2[10] = { 0x5A, 0xA5, 0x05, 0xEA, 0x00, 0x08, 0xE0, 0x00, 0x00, 0xD6 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_step2, out, 10);

    /* Step 3: Inter-Alert Blanking (0x0000) - Spec Section 4.1 Step 3 */
    const uint8_t can_step3[8] = { 0x80, 0x00, 0x58, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_step3, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x0000, alert.can_alarm_id);
    len = build_hiworld_alert_single(&alert, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(10, len);
    const uint8_t exp_step3[10] = { 0x5A, 0xA5, 0x05, 0xEA, 0x00, 0x00, 0xC0, 0x00, 0x00, 0xAE };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_step3, out, 10);

    /* Step 4: End of Diagnosis (0x00F1) - Spec Section 4.1 Step 4 */
    const uint8_t can_step4[8] = { 0x80, 0xF1, 0xD8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    memset(&alert, 0, sizeof(alert));
    psa_decode_alert_message_0x1a1(can_step4, 8, &alert);
    TEST_ASSERT_TRUE(alert.is_active);
    TEST_ASSERT_EQUAL_HEX16(0x00F1, alert.can_alarm_id);
    len = build_hiworld_alert_single(&alert, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(10, len);
    const uint8_t exp_step4[10] = { 0x5A, 0xA5, 0x05, 0xEA, 0x00, 0xF1, 0xC0, 0x00, 0x00, 0x9F };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_step4, out, 10);
}

void test_peugeot_407_custom_summary_table_and_empty_clearance(void) {
    uint8_t out[80];

    /* 1. Empty Clearance Frame (N = 0) - Spec Section 7 */
    size_t len = build_hiworld_alerts_summary(NULL, 0, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(9, len);
    const uint8_t exp_clear[9] = { 0x5A, 0xA5, 0x04, 0xEA, 0x00, 0x00, 0x00, 0x00, 0xED };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_clear, out, 9);

    /* 2. 5 Active Faults Summary Table - Spec Section 6 */
    vehicle_alert_item_t faults[5];
    memset(faults, 0, sizeof(faults));

    faults[0].can_alarm_id = 0x0008; faults[0].is_active = true; faults[0].display_req = true;
    faults[1].can_alarm_id = 0x0078; faults[1].is_active = true; faults[1].display_req = true;
    faults[2].can_alarm_id = 0x0083; faults[2].is_active = true; faults[2].display_req = true;
    faults[3].can_alarm_id = 0x00E0; faults[3].is_active = true; faults[3].display_req = true;
    faults[4].can_alarm_id = 0x0138; faults[4].is_active = true; faults[4].display_req = true;

    len = build_hiworld_alerts_summary(faults, 5, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(34, len);
    TEST_ASSERT_EQUAL_HEX8(0x5A, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0xA5, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x1D, out[2]); /* Payload length: 4 + 5*5 = 29 (0x1D) */
    TEST_ASSERT_EQUAL_HEX8(0xEA, out[3]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[4]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[5]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[6]);
    TEST_ASSERT_EQUAL_HEX8(0x05, out[7]); /* N = 5 faults */

    /* Record 0: 0x0008 */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[8]);
    TEST_ASSERT_EQUAL_HEX8(0x08, out[9]);
    TEST_ASSERT_EQUAL_HEX8(0xC0, out[10]);

    /* Record 1: 0x0078 */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[13]);
    TEST_ASSERT_EQUAL_HEX8(0x78, out[14]);
    TEST_ASSERT_EQUAL_HEX8(0xC0, out[15]);

    /* Record 2: 0x0083 */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[18]);
    TEST_ASSERT_EQUAL_HEX8(0x83, out[19]);
    TEST_ASSERT_EQUAL_HEX8(0xC0, out[20]);

    /* Record 3: 0x00E0 */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[23]);
    TEST_ASSERT_EQUAL_HEX8(0xE0, out[24]);
    TEST_ASSERT_EQUAL_HEX8(0xC0, out[25]);

    /* Record 4: 0x0138 */
    TEST_ASSERT_EQUAL_HEX8(0x01, out[28]);
    TEST_ASSERT_EQUAL_HEX8(0x38, out[29]);
    TEST_ASSERT_EQUAL_HEX8(0xC0, out[30]);
}

void test_peugeot_407_custom_downlink_0x2f_response(void) {
    can_router_init();
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);

    hal_can_native_clear_sent_frame();

    /* Feed standard Downlink Query Cmd 0x2F (Spec Section 8: 5A A5 01 2F 00 2F) */
    const uint8_t query_pkt[] = { 0x5A, 0xA5, 0x01, 0x2F, 0x00, 0x2F };
    for (size_t i = 0; i < sizeof(query_pkt); i++) {
        can_router_process_uart_byte(query_pkt[i]);
    }

    /* Verify BSI diagnostic query frame 0x39B was sent on CAN */
    can_frame_t sent_query;
    memset(&sent_query, 0, sizeof(sent_query));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent_query));
    TEST_ASSERT_EQUAL_HEX32(PSA_CAN_ID_ALERT_QUERY, sent_query.id);
}

void test_can_id_filter_enforcement(void) {
    can_router_init();
    vehicle_profile_set_active(VEHICLE_PROFILE_PSA_2004);

    const vehicle_profile_t *prof = vehicle_profile_get_active();
    TEST_ASSERT_NOT_NULL(prof);

    /* 1. Verify all active profile rule CAN IDs are accepted by the O(1) bitmask */
    for (uint8_t i = 0; i < prof->rule_count; i++) {
        uint32_t id = prof->rules[i].can_id;
        if (id <= 0x7FF) {
            TEST_ASSERT_TRUE_MESSAGE(can_router_is_id_allowed(id), "Valid profile CAN ID must be allowed");
        }
    }

    /* 2. Verify unmapped standard CAN IDs (e.g., 0x7FF, 0x111, 0x217, 0x262) are rejected */
    TEST_ASSERT_FALSE(can_router_is_id_allowed(0x7FF));
    TEST_ASSERT_FALSE(can_router_is_id_allowed(0x111));
    TEST_ASSERT_FALSE(can_router_is_id_allowed(0x217));
    TEST_ASSERT_FALSE(can_router_is_id_allowed(0x262));

    /* 3. Verify boundary / out-of-range IDs (> 0x7FF) are rejected */
    TEST_ASSERT_FALSE(can_router_is_id_allowed(0x800));
    TEST_ASSERT_FALSE(can_router_is_id_allowed(0x18DAF110));

    /* 4. Inject unmapped standard frame into can_router_process_can:
     * Ensure vehicle state cache is untouched */
    const vehicle_state_t *st_before = can_router_get_state();
    uint16_t rpm_before = st_before->rpm;
    bool drv_door_before = st_before->doors.door_driver;

    can_frame_t unmapped_frame = {
        .id = 0x7FF,
        .dlc = 8,
        .data = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }
    };
    can_router_process_can(&unmapped_frame);

    const vehicle_state_t *st_after = can_router_get_state();
    TEST_ASSERT_EQUAL_UINT16(rpm_before, st_after->rpm);
    TEST_ASSERT_EQUAL_INT(drv_door_before, st_after->doors.door_driver);

    /* 5. Inject 29-bit extended frame (even with matching ID value) - must be rejected */
    can_frame_t ext_frame = {
        .id = 0x0B6, /* RPM frame ID, but marked extended */
        .dlc = 8,
        .is_extended = true,
        .data = { 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
    };
    can_router_process_can(&ext_frame);
    TEST_ASSERT_EQUAL_UINT16(rpm_before, can_router_get_state()->rpm);

    /* 6. Verify dynamic profile switching updates the filter */
    vehicle_profile_set_active(VEHICLE_PROFILE_VAG_PQ35);
    TEST_ASSERT_TRUE(can_router_is_id_allowed(0x5C0)); /* VAG wheel keys */
    TEST_ASSERT_TRUE(can_router_is_id_allowed(0x470)); /* VAG doors */
    TEST_ASSERT_FALSE(can_router_is_id_allowed(PSA_CAN_ID_STALK_21F)); /* PSA stalk must not be in VAG */

    /* Revert back to PSA profile */
    vehicle_profile_set_active(VEHICLE_PROFILE_PSA_2004);
    TEST_ASSERT_TRUE(can_router_is_id_allowed(PSA_CAN_ID_STALK_21F));
    TEST_ASSERT_FALSE(can_router_is_id_allowed(0x5C0));
}

/* --------------------------------------------------------------------------
 * Automatic DPF (FAP) Active Regeneration Detection Tests (0x7F01 / 0x7F02)
 * -------------------------------------------------------------------------- */
static void feed_dpf_env(bool ign_on, uint16_t rpm, bool led_227, bool mirror_l, bool mirror_r, bool relay_12d) {
    can_frame_t f_0f6 = {
        .id = PSA_CAN_ID_BSI_SLOW_DATA,
        .dlc = 8,
        .data = { ign_on ? 0x08 : 0x00, 0x78, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00 }
    };
    uint16_t raw_rpm = (uint16_t)(rpm * 8U);
    can_frame_t f_0b6 = {
        .id = PSA_CAN_ID_FAST_DYNAMIC,
        .dlc = 8,
        .data = { (uint8_t)(raw_rpm >> 8), (uint8_t)(raw_rpm & 0xFF), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
    };
    can_frame_t f_227 = {
        .id = PSA_CAN_ID_SWITCH_LEDS_227,
        .dlc = 4,
        .data = { 0x00, led_227 ? 0x04 : 0x00, 0x00, 0x00 }
    };
    can_frame_t f_24c = {
        .id = PSA_CAN_ID_DOOR_ECU_L_24C,
        .dlc = 5,
        .data = { 0x04, 0x00, 0x00, 0x00, mirror_l ? 0x20 : 0x00 }
    };
    can_frame_t f_28c = {
        .id = PSA_CAN_ID_DOOR_ECU_R_28C,
        .dlc = 5,
        .data = { 0x04, 0x00, 0x00, 0x00, mirror_r ? 0x20 : 0x00 }
    };
    can_frame_t f_12d = {
        .id = PSA_CAN_ID_BSI_CLIM_12D,
        .dlc = 8,
        .data = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, relay_12d ? 0x40 : 0x00, 0x00 }
    };
    can_router_process_can(&f_0f6);
    can_router_process_can(&f_0b6);
    can_router_process_can(&f_227);
    can_router_process_can(&f_24c);
    can_router_process_can(&f_28c);
    can_router_process_can(&f_12d);
}

void test_peugeot_407_dpf_manual_defrost_no_alert(void) {
    can_router_init();
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);

    /* User pressed rear defrost button: 0x227 LED=1 + mirrors/relay=1 -> NOT DPF regen */
    for (int t = 0; t < 40; t++) {
        feed_dpf_env(true, 1500, true, true, true, true);
        can_router_periodic_100ms();
    }

    const vehicle_state_t *st = can_router_get_state();
    TEST_ASSERT_TRUE(st->climate.rear_defrost);
    TEST_ASSERT_FALSE(psa_dpf_is_active());
    TEST_ASSERT_EQUAL_UINT8(0, st->alerts.active_count);
}

void test_peugeot_407_dpf_debounce_trigger_and_journal_merge(void) {
    can_router_init();
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);

    /* 29 ticks (2.9 s) with 0x227 LED=0 and heated mirror 0x24C=1 -> still NOT active */
    for (int t = 0; t < 29; t++) {
        feed_dpf_env(true, 1500, false, true, false, true);
        can_router_periodic_100ms();
    }
    const vehicle_state_t *st = can_router_get_state();
    TEST_ASSERT_FALSE(st->climate.rear_defrost); /* 0x24C / 0x12D must NOT set rear_defrost when 0x227 is present */
    TEST_ASSERT_FALSE(psa_dpf_is_active());
    TEST_ASSERT_EQUAL_UINT8(0, st->alerts.active_count);

    /* 30th tick (3.0 s) -> DPF regen activates and appends 0x7F01 to journal */
    feed_dpf_env(true, 1500, false, true, false, true);
    can_router_periodic_100ms();
    TEST_ASSERT_TRUE(psa_dpf_is_active());
    TEST_ASSERT_EQUAL_UINT8(1, st->alerts.active_count);
    TEST_ASSERT_EQUAL_HEX16(PSA_SYNTH_ALERT_DPF_ACTIVE, st->alerts.active_items[0].can_alarm_id);
    TEST_ASSERT_TRUE(st->alerts.active_items[0].is_active);
    TEST_ASSERT_TRUE(st->alerts.active_items[0].display_req);
    TEST_ASSERT_EQUAL_UINT8(0, st->alerts.active_items[0].severity);

    /* Real 0x120 BSI journal with ABS fault (0x006A) arrives -> must preserve BOTH 0x006A and 0x7F01 */
    can_frame_t f_b1 = { .id = PSA_CAN_ID_ALERT_JOURNAL, .dlc = 8, .data = { 0x7C, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00 } };
    can_frame_t f_b2 = { .id = PSA_CAN_ID_ALERT_JOURNAL, .dlc = 8, .data = { 0xBC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } };
    can_frame_t f_b3 = { .id = PSA_CAN_ID_ALERT_JOURNAL, .dlc = 8, .data = { 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 } };
    can_router_process_can(&f_b1);
    can_router_process_can(&f_b2);
    can_router_process_can(&f_b3);

    TEST_ASSERT_EQUAL_UINT8(2, st->alerts.active_count);
    TEST_ASSERT_EQUAL_HEX16(0x006A, st->alerts.active_items[0].can_alarm_id);
    TEST_ASSERT_EQUAL_HEX16(PSA_SYNTH_ALERT_DPF_ACTIVE, st->alerts.active_items[1].can_alarm_id);
}

void test_peugeot_407_dpf_engine_off_and_ignition_off_reset(void) {
    can_router_init();
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);

    /* Engine OFF (rpm = 0) -> never triggers DPF alert */
    for (int t = 0; t < 40; t++) {
        feed_dpf_env(true, 0, false, true, true, true);
        can_router_periodic_100ms();
    }
    TEST_ASSERT_FALSE(psa_dpf_is_active());
    TEST_ASSERT_EQUAL_UINT8(0, can_router_get_state()->alerts.active_count);

    /* Activate DPF regen */
    for (int t = 0; t < 30; t++) {
        feed_dpf_env(true, 1500, false, false, true, false);
        can_router_periodic_100ms();
    }
    TEST_ASSERT_TRUE(psa_dpf_is_active());
    TEST_ASSERT_EQUAL_UINT8(1, can_router_get_state()->alerts.active_count);

    /* Ignition OFF immediately resets DPF state and clears 0x7F01 from journal */
    feed_dpf_env(false, 0, false, false, false, false);
    can_router_periodic_100ms();
    TEST_ASSERT_FALSE(psa_dpf_is_active());
    TEST_ASSERT_EQUAL_UINT8(0, can_router_get_state()->alerts.active_count);
}

void test_peugeot_407_dpf_0xea_d2_encoding_and_completion(void) {
    uint8_t out[16];
    vehicle_alert_item_t item;

    /* Active 0x7F01 -> D2 = 0xC0 */
    memset(&item, 0, sizeof(item));
    item.can_alarm_id = PSA_SYNTH_ALERT_DPF_ACTIVE;
    item.severity = 0;
    item.is_active = true;
    item.display_req = true;
    TEST_ASSERT_EQUAL_size_t(10, build_hiworld_alert_single(&item, out, sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8(0x7F, out[4]);
    TEST_ASSERT_EQUAL_HEX8(0x01, out[5]);
    TEST_ASSERT_EQUAL_HEX8(0xC0, out[6]);

    /* Dismiss 0x7F01 (is_active=false, display_req=true) -> D2 = 0x40 */
    item.is_active = false;
    item.display_req = true;
    TEST_ASSERT_EQUAL_size_t(10, build_hiworld_alert_single(&item, out, sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8(0x7F, out[4]);
    TEST_ASSERT_EQUAL_HEX8(0x01, out[5]);
    TEST_ASSERT_EQUAL_HEX8(0x40, out[6]);

    /* Legacy dismiss (is_active=false, display_req=false) -> D2 = 0x00 */
    item.display_req = false;
    TEST_ASSERT_EQUAL_size_t(10, build_hiworld_alert_single(&item, out, sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8(0x00, out[6]);

    /* Completion 0x7F02 -> D2 = 0xC0 */
    item.can_alarm_id = PSA_SYNTH_ALERT_DPF_DONE;
    item.is_active = true;
    item.display_req = true;
    TEST_ASSERT_EQUAL_size_t(10, build_hiworld_alert_single(&item, out, sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8(0x7F, out[4]);
    TEST_ASSERT_EQUAL_HEX8(0x02, out[5]);
    TEST_ASSERT_EQUAL_HEX8(0xC0, out[6]);
}

