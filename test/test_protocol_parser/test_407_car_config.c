#include "unity.h"
#include "profiles/peugeot_407.h"
#include "core/can_router.h"
#include "core/vehicle_profile.h"
#include "protocols/hu_protocol.h"
#include "protocols/hu_protocol_driver.h"
#include "protocols/hiworld_psa_builders.h"
#include "protocols/hiworld_connection.h"
#include <string.h>

bool hal_can_native_get_last_sent_frame(can_frame_t *out_frame);
void hal_can_native_clear_sent_frame(void);
size_t hal_can_native_get_sent_history(can_frame_t *out_frames, size_t max_count);

void setUp_peugeot_407_car_config(void) {
    psa_car_config_init();
    hal_can_native_clear_sent_frame();
}

/* Vector 1: Headunit Configures Follow-Me-Home Headlamps to 30 Seconds */
void test_peugeot_407_car_config_vector1_follow_me_home_downlink(void) {
    setUp_peugeot_407_car_config();

    /* 5A A5 02 7B 06 02 84 */
    const uint8_t hu_packet[] = { 0x5A, 0xA5, 0x02, 0x7B, 0x06, 0x02, 0x84 };
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);
    for (size_t i = 0; i < sizeof(hu_packet); i++) {
        hu_protocol_feed_byte(hu_packet[i]);
    }

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent.dlc);
    TEST_ASSERT_EQUAL_UINT8(0x01, sent.data[0]); /* Profile 1 with Bit 2 = 0 */
    TEST_ASSERT_TRUE((sent.data[2] & 0x20) != 0); /* Follow-Me-Home ON */
    TEST_ASSERT_EQUAL_UINT8(0x02, sent.data[2] & 0x03); /* 30 seconds */
}

/* Vector 2: Headunit Enables Daytime Running Lights (DRL = ON) */
void test_peugeot_407_car_config_vector2_drl_downlink(void) {
    setUp_peugeot_407_car_config();

    /* 5A A5 02 7B 05 01 82 */
    const uint8_t hu_packet[] = { 0x5A, 0xA5, 0x02, 0x7B, 0x05, 0x01, 0x82 };
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);
    for (size_t i = 0; i < sizeof(hu_packet); i++) {
        hu_protocol_feed_byte(hu_packet[i]);
    }

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent.dlc);
    TEST_ASSERT_EQUAL_UINT8(0x01, sent.data[0]);
    TEST_ASSERT_TRUE((sent.data[3] & 0x40) != 0); /* DRL bit 6 ON */
}

/* Vector 3: Headunit Enables Rear Wiper in Reverse Gear */
void test_peugeot_407_car_config_vector3_rear_wiper_downlink(void) {
    setUp_peugeot_407_car_config();

    /* 5A A5 02 7B 01 01 7E */
    const uint8_t hu_packet[] = { 0x5A, 0xA5, 0x02, 0x7B, 0x01, 0x01, 0x7E };
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);
    for (size_t i = 0; i < sizeof(hu_packet); i++) {
        hu_protocol_feed_byte(hu_packet[i]);
    }

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent.dlc);
    TEST_ASSERT_EQUAL_UINT8(0x01, sent.data[0]);
    TEST_ASSERT_TRUE((sent.data[5] & 0x10) != 0); /* Rear wiper bit 4 ON */
}

/* Vector 4: BSI Broadcasts Configuration State (0x260 Settings & 0x361 Availability) */
void test_peugeot_407_car_config_vector4_bsi_to_uplink_0x76(void) {
    setUp_peugeot_407_car_config();

    /* 1. CAN frame from BSI: ID: 0x260, DLC: 8, Data: 01 03 B1 40 00 D0 00 10 (Profile 1 - State A) */
    const uint8_t can_data_260[8] = { 0x01, 0x03, 0xB1, 0x40, 0x00, 0xD0, 0x00, 0x10 };
    vehicle_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));

    psa_decode_config_0x260(&cfg, can_data_260, sizeof(can_data_260));

    /* Verify decoded fields */
    TEST_ASSERT_TRUE(cfg.directional_headlights);
    TEST_ASSERT_TRUE(cfg.follow_me_home);
    TEST_ASSERT_EQUAL_UINT8(15, cfg.follow_me_home_sec);
    TEST_ASSERT_TRUE(cfg.auto_lighting_enabled);
    TEST_ASSERT_TRUE(cfg.drl_enabled);
    TEST_ASSERT_FALSE(cfg.auto_door_lock);
    TEST_ASSERT_FALSE(cfg.selective_boot_unlock);
    TEST_ASSERT_FALSE(cfg.motorized_tailgate); /* B1[5] is 0 in B1=0x03 (B5[7] is AAS Visual) */
    TEST_ASSERT_TRUE(cfg.parking_radar_enabled);
    TEST_ASSERT_TRUE(cfg.rear_wiper_reverse);
    TEST_ASSERT_EQUAL_UINT8(0, cfg.ambient_lighting_level);
    TEST_ASSERT_EQUAL_UINT8(1, cfg.active_profile_id);

    /* Serialize to Hiworld Cmd 0x76 CentralState1:
     * Byte 0: 0x50 (0x40 Radar Enabled | 0x10 Auto Headlights)
     * Byte 1: 0x85 (0x80 Wiper | 0x04 DRL | 0x01 Follow 15s)
     * CS: (0x02 + 0x76 + 0x50 + 0x85 - 1) & 0xFF = 0x4C */
    uint8_t out[16];
    size_t out_len = build_hiworld_central_state1(&cfg, out, sizeof(out));

    const uint8_t expected_on[7] = { 0x5A, 0xA5, 0x02, 0x76, 0x50, 0x85, 0x4C };
    TEST_ASSERT_EQUAL_UINT32(7, out_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_on, out, 7);

    /* Test 60s Follow-Me-Home encoding format: 01 03 B4 40 00 D0 00 10 (bit 2 = 1 -> 60s) */
    const uint8_t can_data_260_60s[8] = { 0x01, 0x03, 0xB4, 0x40, 0x00, 0xD0, 0x00, 0x10 };
    memset(&cfg, 0, sizeof(cfg));
    psa_decode_config_0x260(&cfg, can_data_260_60s, sizeof(can_data_260_60s));
    TEST_ASSERT_TRUE(cfg.follow_me_home);
    TEST_ASSERT_EQUAL_UINT8(60, cfg.follow_me_home_sec);
    TEST_ASSERT_TRUE(cfg.auto_lighting_enabled);
    out_len = build_hiworld_central_state1(&cfg, out, sizeof(out));
    const uint8_t expected_60s[7] = { 0x5A, 0xA5, 0x02, 0x76, 0x50, 0x87, 0x4E };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_60s, out, 7);

    /* Test 30s Follow-Me-Home encoding format: 01 03 B2 40 00 D0 00 10 (bit 1 = 1 -> 30s) */
    const uint8_t can_data_260_30s[8] = { 0x01, 0x03, 0xB2, 0x40, 0x00, 0xD0, 0x00, 0x10 };
    memset(&cfg, 0, sizeof(cfg));
    psa_decode_config_0x260(&cfg, can_data_260_30s, sizeof(can_data_260_30s));
    TEST_ASSERT_TRUE(cfg.follow_me_home);
    TEST_ASSERT_EQUAL_UINT8(30, cfg.follow_me_home_sec);
    TEST_ASSERT_TRUE(cfg.auto_lighting_enabled);
    out_len = build_hiworld_central_state1(&cfg, out, sizeof(out));
    const uint8_t expected_30s[7] = { 0x5A, 0xA5, 0x02, 0x76, 0x50, 0x86, 0x4D };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_30s, out, 7);

    /* State B: Follow-Me-Home & DRL OFF: 01 03 91 00 00 D0 00 10 */
    const uint8_t can_data_260_off[8] = { 0x01, 0x03, 0x91, 0x00, 0x00, 0xD0, 0x00, 0x10 };
    memset(&cfg, 0, sizeof(cfg));
    psa_decode_config_0x260(&cfg, can_data_260_off, sizeof(can_data_260_off));
    TEST_ASSERT_FALSE(cfg.follow_me_home);
    TEST_ASSERT_FALSE(cfg.drl_enabled);
    TEST_ASSERT_TRUE(cfg.auto_lighting_enabled);
    out_len = build_hiworld_central_state1(&cfg, out, sizeof(out));
    const uint8_t expected_off[7] = { 0x5A, 0xA5, 0x02, 0x76, 0x50, 0x80, 0x47 };
    TEST_ASSERT_EQUAL_UINT32(7, out_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_off, out, 7);

    /* 2. CAN frame from BSI: ID: 0x361, DLC: 6, Data: 01 01 91 40 30 10 (Menu Availability) */
    const uint8_t can_data_361[6] = { 0x01, 0x01, 0x91, 0x40, 0x30, 0x10 };
    psa_decode_config_0x361(can_data_361, sizeof(can_data_361));

    uint8_t feat1[2], feat2[8];
    psa_car_config_get_feature_enables(feat1, feat2);

    /* Cmd 0x71: 0x27 (0x20 AAS | 0x04 DRL | 0x03 Follow), 0x08 (Selective Unlock B2[7]) */
    TEST_ASSERT_EQUAL_HEX8(0x27, feat1[0]);
    TEST_ASSERT_EQUAL_HEX8(0x08, feat1[1]);

    /* Cmd 0x72: 0x83 (0x80 Boot Lock B1[0] | 0x02 TPMS B5[4] | 0x01 Profile), B3=0x10 (Auto Light B2[0]) */
    TEST_ASSERT_EQUAL_HEX8(0x83, feat2[0]);
    TEST_ASSERT_EQUAL_HEX8(0x04, feat2[1]);
    TEST_ASSERT_EQUAL_HEX8(0x10, feat2[3]);
    TEST_ASSERT_EQUAL_HEX8(0x02, feat2[5]);

    /* Full-equipment 0x361 vector: adds Ambiance B4[2], Directional B3[7], Rear Wiper B3[5], Auto Lock B2[6] */
    const uint8_t can_data_361_full[6] = { 0x01, 0x01, 0xD1, 0xE0, 0x34, 0x10 };
    psa_decode_config_0x361(can_data_361_full, sizeof(can_data_361_full));
    psa_car_config_get_feature_enables(feat1, feat2);
    TEST_ASSERT_EQUAL_HEX8(0xA7, feat1[0]);
    TEST_ASSERT_EQUAL_HEX8(0xA8, feat1[1]);
    TEST_ASSERT_EQUAL_HEX8(0xC3, feat2[0]);
    TEST_ASSERT_EQUAL_HEX8(0x10, feat2[3]);
}

/* Extended Convenience & Personalization Settings Downlink */
void test_peugeot_407_car_config_extended_settings_downlink(void) {
    setUp_peugeot_407_car_config();

    /* Selective Door Unlocking (0x7B setting 0x04 -> B1[7]) */
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x04, 1));
    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent.dlc);
    TEST_ASSERT_EQUAL_UINT8(0x01, sent.data[0]);
    TEST_ASSERT_TRUE((sent.data[1] & 0x80) != 0);
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[4]);

    /* Ambiance / Mood Lighting (0x7B setting 0x0A -> B3[7], never touches B2) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x0A, 0x8C));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_TRUE((sent.data[3] & 0x80) != 0);
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[2] & 0x0F);

    /* Parking Radar AAS Toggle (0x7B setting 0x0B -> combined B5[7:6] = 0xC0) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x0B, 0x01));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0xC0, sent.data[5] & 0xC0);

    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x0B, 0x00));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[5] & 0xC0);

    /* Auto Door Lock while Driving (0x7B setting 0x0C -> B1[4]) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x0C, 0x01));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_UINT8(0x01, sent.data[0]);
    TEST_ASSERT_TRUE((sent.data[1] & 0x10) != 0);
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[4]);

    /* Boot Permanent Locking (0x7D setting 0x01 -> B1[5], must NOT touch B5[7]) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x01, 0x01));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_TRUE((sent.data[1] & 0x20) != 0);
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[5] & 0x80);

    /* Directional Headlights (0x7D setting 0x02) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x02, 0x01));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_TRUE((sent.data[2] & 0x80) != 0);

    /* TPMS Calibration (0x7D setting 0x03): safe no-op on 407 direct TPMS (must NOT collide on BSI 0x221) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x03, 0x01));
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));

    /* Driver Profile Select (0x7D setting 0x0B, profile 2): RT4 set_current_profile sets B0=0x06 (B0[2]=1) & B1..B7=0 */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x0B, 0x01));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    const uint8_t exp_profile2_switch[8] = { 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_profile2_switch, sent.data, 8);

    /* Zone Temp Sync (0x7D setting 0x24) -> Injects 0x1ED (val 1 = Mono, clear bit 4) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x24, 0x01));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x1ED, sent.id);
    TEST_ASSERT_EQUAL_UINT8(1, sent.dlc);
    TEST_ASSERT_EQUAL_UINT8(0x00, sent.data[0]);

    /* Climate Dual/Mono Sync (0x3B setting 0x0F) -> Injects 0x1ED */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x0F, 0x00)); /* val 0 = Dual, set bit 4 */
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x1ED, sent.id);
    TEST_ASSERT_EQUAL_UINT8(1, sent.dlc);
    TEST_ASSERT_EQUAL_UINT8(0x10, sent.data[0]);
}

/* CentralState2 Hiworld Serial Builder */
void test_peugeot_407_car_config_central_state2_builder(void) {
    vehicle_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.motorized_tailgate = true;
    cfg.directional_headlights = true;
    cfg.auto_lighting_enabled = true;
    cfg.active_profile_id = 2;
    cfg.cluster_dimmer = 10;

    vehicle_state_t st;
    memset(&st, 0, sizeof(st));
    st.climate.dual_mode = false; /* Mono mode active */

    uint8_t out[16];
    size_t len = build_hiworld_central_state2(&cfg, &st, out, sizeof(out));

    TEST_ASSERT_EQUAL_UINT32(13, len);
    TEST_ASSERT_EQUAL_HEX8(0x5A, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0xA5, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x08, out[2]);
    TEST_ASSERT_EQUAL_HEX8(0x79, out[3]);
    TEST_ASSERT_EQUAL_HEX8(0xC0, out[4]); /* 0x80 (tailgate) | 0x40 (directional) */
    TEST_ASSERT_EQUAL_HEX8(0x20, out[5]); /* Profile > 1 -> 0x20 */
    TEST_ASSERT_EQUAL_HEX8(0x28, out[6]); /* Dimmer 10 << 2 = 40 = 0x28 */
    TEST_ASSERT_EQUAL_HEX8(0x10, out[7]); /* B3[4]: Auto Light ON */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[8]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[9]);
    TEST_ASSERT_EQUAL_HEX8(0x0A, out[10]); /* B6[3] Directional ON (0x08) | B6[1] Mono mode (0x02) */
    TEST_ASSERT_EQUAL_HEX8(0x00, out[11]); /* Reserved */

    /* Verify checksum */
    uint8_t sum = 0;
    for (size_t i = 2; i < 12; i++) sum = (uint8_t)(sum + out[i]);
    uint8_t expected_cs = (uint8_t)((sum - 1) & 0xFF);
    TEST_ASSERT_EQUAL_HEX8(expected_cs, out[12]);

    /* Verify Auto Light OFF and Directional Headlights OFF clear B3[4] and B6[3] */
    cfg.auto_lighting_enabled = false;
    cfg.directional_headlights = false;
    len = build_hiworld_central_state2(&cfg, &st, out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT32(13, len);
    TEST_ASSERT_EQUAL_HEX8(0x80, out[4]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[7]);
    TEST_ASSERT_EQUAL_HEX8(0x02, out[10]); /* Mono mode preserved, B6[3] cleared */
}

/* Boundary & Safe Guard Tests */
void test_peugeot_407_car_config_boundary_and_guards(void) {
    setUp_peugeot_407_car_config();

    vehicle_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));

    /* NULL pointers and short DLC */
    psa_decode_config_0x361(NULL, 6);
    psa_decode_config_0x361((const uint8_t *)"12345", 5);

    psa_decode_config_0x260(NULL, (const uint8_t *)"12345678", 8);
    psa_decode_config_0x260(&cfg, NULL, 8);
    psa_decode_config_0x260(&cfg, (const uint8_t *)"1234567", 7);
    TEST_ASSERT_FALSE(cfg.follow_me_home);

    /* Non-profile 1 frame in 0x260 should be ignored */
    const uint8_t frame_prof2[8] = { 0x02, 0x03, 0x92, 0xC0, 0x00, 0xD0, 0x00, 0x10 };
    psa_decode_config_0x260(&cfg, frame_prof2, 8);
    TEST_ASSERT_FALSE(cfg.follow_me_home);

    /* Invalid setting ID in apply downlink */
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_ERROR, psa_car_config_apply_downlink(0x7B, 0xFF, 1));
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_ERROR, psa_car_config_apply_downlink(0x7D, 0xFF, 1));
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_ERROR, psa_car_config_apply_downlink(0x99, 0x01, 1));

    /* Small buffer for builders */
    uint8_t small_buf[4];
    TEST_ASSERT_EQUAL_UINT32(0, build_hiworld_central_state1(&cfg, small_buf, sizeof(small_buf)));
    TEST_ASSERT_EQUAL_UINT32(0, build_hiworld_central_state2(&cfg, NULL, small_buf, sizeof(small_buf)));
}

void test_peugeot_407_car_config_disconnected_mdf_authority(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* 1. Initial boot: receive 0x260 from BSI with Follow-Me-Home 15s (0xB1) */
    can_frame_t frame_bsi;
    memset(&frame_bsi, 0, sizeof(frame_bsi));
    frame_bsi.id  = 0x260;
    frame_bsi.dlc = 8;
    const uint8_t bsi_data_15s[8] = { 0x01, 0x03, 0xB1, 0x40, 0x00, 0xD0, 0x00, 0x10 };
    memcpy(frame_bsi.data, bsi_data_15s, 8);

    can_router_process_can(&frame_bsi);
    TEST_ASSERT_TRUE(psa_car_config_is_cached_valid());
    TEST_ASSERT_FALSE(psa_car_config_is_mdf_present());

    vehicle_config_t cfg;
    psa_car_config_get_cached(&cfg);
    TEST_ASSERT_TRUE(cfg.follow_me_home);
    TEST_ASSERT_EQUAL_UINT8(15, cfg.follow_me_home_sec);

    /* 2. HU Downlink: User selects 30 seconds (Cmd 0x7B setting 0x06 val 2) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_TRUE(can_router_set_car_config(0x7B, 0x06, 0x02));

    psa_car_config_get_cached(&cfg);
    TEST_ASSERT_TRUE(cfg.follow_me_home);
    TEST_ASSERT_EQUAL_UINT8(30, cfg.follow_me_home_sec);

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_UINT8(0x02, sent.data[2] & 0x07); /* One-hot bit 1 = 30s */

    /* 3. Static BSI 0x260 EEPROM frame arrives (still containing 0xB1 / 15s) while MDF is disconnected */
    can_router_process_can(&frame_bsi);

    /* Assert that standalone authority preserved the user's 30s setting without reverting */
    psa_car_config_get_cached(&cfg);
    TEST_ASSERT_TRUE(cfg.follow_me_home);
    TEST_ASSERT_EQUAL_UINT8(30, cfg.follow_me_home_sec);

    /* 4. HU Downlink: User selects 60 seconds (val 3) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_TRUE(can_router_set_car_config(0x7B, 0x06, 0x03));

    psa_car_config_get_cached(&cfg);
    TEST_ASSERT_TRUE(cfg.follow_me_home);
    TEST_ASSERT_EQUAL_UINT8(60, cfg.follow_me_home_sec);

    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_UINT8(0x04, sent.data[2] & 0x07); /* One-hot bit 2 = 60s */

    /* 5. Simulate MDF reconnect on workbench (0x525 arrives) */
    can_frame_t frame_mdf;
    memset(&frame_mdf, 0, sizeof(frame_mdf));
    frame_mdf.id  = PSA_CAN_ID_MDF_DIAG_525;
    frame_mdf.dlc = 8;
    frame_mdf.data[0] = 0x00;
    frame_mdf.data[1] = 0x88;
    frame_mdf.data[2] = 0x40;
    frame_mdf.data[5] = 0x75;
    frame_mdf.data[6] = 0x28;
    frame_mdf.data[7] = 0x33;
    can_router_process_can(&frame_mdf);

    TEST_ASSERT_TRUE(psa_car_config_is_mdf_present());

    /* With physical MDF present, BSI 0x260 update is authoritative */
    can_router_process_can(&frame_bsi);
    psa_car_config_get_cached(&cfg);
    TEST_ASSERT_TRUE(cfg.follow_me_home);
    TEST_ASSERT_EQUAL_UINT8(15, cfg.follow_me_home_sec);
}

void test_peugeot_407_car_config_bsi_rejection_timeout(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* 1. Initial boot: receive 0x260 from BSI with Follow-Me-Home 15s (0xB1) */
    can_frame_t frame_bsi = { .id = 0x260, .dlc = 8, .data = { 0x01, 0x03, 0xB1, 0x40, 0x00, 0xD0, 0x00, 0x10 } };
    can_router_process_can(&frame_bsi);

    vehicle_config_t cfg;
    psa_car_config_get_cached(&cfg);
    TEST_ASSERT_EQUAL_UINT8(15, cfg.follow_me_home_sec);

    /* 2. HU Downlink: User selects 60s (val 3) */
    TEST_ASSERT_TRUE(can_router_set_car_config(0x7B, 0x06, 0x03));
    psa_car_config_get_cached(&cfg);
    TEST_ASSERT_EQUAL_UINT8(60, cfg.follow_me_home_sec);

    /* Turn ignition ON so periodic timer runs */
    can_frame_t f_ign = { .id = PSA_CAN_ID_REVERSE_IGNITION, .dlc = 8, .data = { 0, 0, 0, 0, 0x01 } };
    can_router_process_can(&f_ign);

    /* 3. Run periodic timer for 49 ticks (4.9s): still pending optimistic 60s */
    for (int i = 0; i < 49; i++) {
        psa_car_config_periodic_100ms();
    }
    psa_car_config_get_cached(&cfg);
    TEST_ASSERT_EQUAL_UINT8(60, cfg.follow_me_home_sec);

    /* 4. 50th tick (5.0s timeout reached): BSI never confirmed (still sending 15s).
     * Firmware reverts back to real BSI state (15s). */
    psa_car_config_periodic_100ms();
    psa_car_config_get_cached(&cfg);
    TEST_ASSERT_EQUAL_UINT8(15, cfg.follow_me_home_sec);
}

void test_peugeot_407_virtual_mdf_periodic_broadcast(void) {
    setUp_peugeot_407_car_config();

    TEST_ASSERT_FALSE(psa_car_config_is_mdf_present());

    /* Turn ignition ON via 0x036 */
    can_frame_t f_ign;
    memset(&f_ign, 0, sizeof(f_ign));
    f_ign.id = PSA_CAN_ID_REVERSE_IGNITION;
    f_ign.dlc = 8;
    f_ign.data[4] = 0x01; /* Active / Ignition ON */
    can_router_process_can(&f_ign);
    hal_can_native_clear_sent_frame();

    /* Call periodic 100ms 4 times: 0x167 is broadcast on every 100ms tick (10 Hz) */
    for (int i = 0; i < 4; i++) {
        psa_car_config_periodic_100ms();
    }
    can_frame_t history[8];
    size_t count = hal_can_native_get_sent_history(history, 8);
    TEST_ASSERT_EQUAL_UINT32(4, count);
    for (size_t i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_HEX32(0x167, history[i].id);
        TEST_ASSERT_EQUAL_UINT8(8, history[i].dlc);
    }

    /* 5th tick (500 ms): 0x0DF, 0x1ED, 0x15B, and 100ms 0x167 emitted */
    hal_can_native_clear_sent_frame();
    psa_car_config_periodic_100ms();

    count = hal_can_native_get_sent_history(history, 8);
    TEST_ASSERT_EQUAL_UINT32(4, count);

    /* Frame 1: 0x0DF (DLC 3): 10 00 50 */
    TEST_ASSERT_EQUAL_HEX32(0x0DF, history[0].id);
    TEST_ASSERT_EQUAL_UINT8(3, history[0].dlc);
    const uint8_t exp_0df[] = { 0x10, 0x00, 0x50 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_0df, history[0].data, 3);

    /* Frame 2: 0x1ED (DLC 1): 0x00 (Mono/Sync mode, A/C ON) */
    TEST_ASSERT_EQUAL_HEX32(0x1ED, history[1].id);
    TEST_ASSERT_EQUAL_UINT8(1, history[1].dlc);
    TEST_ASSERT_EQUAL_HEX8(0x00, history[1].data[0]);

    /* Frame 3: 0x15B (DLC 8): Cold-boot sentinel before first valid 0x260 Profile 1 */
    TEST_ASSERT_EQUAL_HEX32(0x15B, history[2].id);
    TEST_ASSERT_EQUAL_UINT8(8, history[2].dlc);
    const uint8_t exp_15b[] = { 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_15b, history[2].data, 8);

    /* Frame 4: 0x167 (DLC 8): Virtual MDF 100ms supervisory frame */
    TEST_ASSERT_EQUAL_HEX32(0x167, history[3].id);
    TEST_ASSERT_EQUAL_UINT8(8, history[3].dlc);

    /* Call periodic ticks 6 to 9 (4 ticks): 0x167 emitted on each 100ms tick */
    hal_can_native_clear_sent_frame();
    for (int i = 0; i < 4; i++) {
        psa_car_config_periodic_100ms();
    }
    count = hal_can_native_get_sent_history(history, 8);
    TEST_ASSERT_EQUAL_UINT32(4, count);
    for (size_t i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_HEX32(0x167, history[i].id);
    }

    /* 10th tick (1000 ms): 500ms cadence (0x0DF, 0x1ED, 0x15B) + 1000ms cadence (0x525, 0x3F6) + 100ms (0x167) */
    hal_can_native_clear_sent_frame();
    psa_car_config_periodic_100ms();

    count = hal_can_native_get_sent_history(history, 8);
    TEST_ASSERT_EQUAL_UINT32(6, count);

    TEST_ASSERT_EQUAL_HEX32(0x0DF, history[0].id);
    TEST_ASSERT_EQUAL_HEX32(0x1ED, history[1].id);
    TEST_ASSERT_EQUAL_HEX32(0x15B, history[2].id);
    TEST_ASSERT_EQUAL_HEX32(0x525, history[3].id);
    TEST_ASSERT_EQUAL_HEX32(0x3F6, history[4].id);
    TEST_ASSERT_EQUAL_HEX32(0x167, history[5].id);
}

void test_peugeot_407_virtual_mdf_suppression_when_ign_off(void) {
    setUp_peugeot_407_car_config();

    /* Inject BSI shutdown countdown 0x036 (Ignition OFF) */
    can_frame_t f_ign;
    memset(&f_ign, 0, sizeof(f_ign));
    f_ign.id = PSA_CAN_ID_REVERSE_IGNITION;
    f_ign.dlc = 8;
    f_ign.data[4] = 0x02; /* Network shutdown countdown */
    can_router_process_can(&f_ign);
    hal_can_native_clear_sent_frame();

    /* 20 periodic ticks (2 seconds): verify ZERO frames transmitted */
    for (int i = 0; i < 20; i++) {
        psa_car_config_periodic_100ms();
    }
    can_frame_t sent;
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));
}

void test_peugeot_407_mdf_coexistence_suppression(void) {
    setUp_peugeot_407_car_config();

    /* Physical OEM MDF transmits 0x525 */
    can_frame_t frame_525;
    memset(&frame_525, 0, sizeof(frame_525));
    frame_525.id  = PSA_CAN_ID_MDF_DIAG_525;
    frame_525.dlc = 8;
    frame_525.data[5] = 0x75;
    frame_525.data[6] = 0x28;
    frame_525.data[7] = 0x33;
    can_router_process_can(&frame_525);

    TEST_ASSERT_TRUE(psa_car_config_is_mdf_present());

    /* 10 periodic ticks: verify NOTHING is transmitted on CAN */
    hal_can_native_clear_sent_frame();
    for (int i = 0; i < 10; i++) {
        psa_car_config_periodic_100ms();
    }
    can_frame_t sent;
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));

    /* Also verify 0x3F6, 0x0DF, and 0x15B independently trigger MFD presence */
    const uint16_t mdf_ids[3] = { PSA_CAN_ID_MDF_TRIP_3F6, PSA_CAN_ID_MDF_STATUS_0DF, PSA_CAN_ID_BSI_PERSO_REQ_15B };
    for (size_t i = 0; i < 3; i++) {
        setUp_peugeot_407_car_config();
        TEST_ASSERT_FALSE(psa_car_config_is_mdf_present());
        can_frame_t f_mdf = { .id = mdf_ids[i], .dlc = 8, .data = { 0x01 } };
        can_router_process_can(&f_mdf);
        TEST_ASSERT_TRUE(psa_car_config_is_mdf_present());
    }
}

void test_peugeot_407_matrix_cluster_page_cycling(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    can_frame_t sent;

    /* Initial state defaults to Idle (0x08) */
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_IDLE, psa_car_config_get_trip_page_mask());

    /* 1. Inject 0x221 press & release: advances to 09 06 FF FF 00 00 00 00 (Instant) */
    hal_can_native_clear_sent_frame();
    can_frame_t f_press = { .id = 0x221, .dlc = 7, .data = { 0xC8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF } };
    can_router_process_can(&f_press);

    hal_can_native_clear_sent_frame();
    can_frame_t f_rel = { .id = 0x221, .dlc = 7, .data = { 0xC0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF } };
    can_router_process_can(&f_rel);

    /* Verify 0x167 is immediately transmitted with 09 06 FF FF 7F FF 00 00 (Instant) */
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x167, sent.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent.dlc);
    const uint8_t exp_p0[] = { 0x09, 0x06, 0xFF, 0xFF, 0x7F, 0xFF, 0x00, 0x00 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_p0, sent.data, 8);
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_INSTANT, psa_car_config_get_trip_page_mask());

    /* 2. Repeat press/release -> advances to 0A 06 FF FF 7F FF 00 00 (Trip 1) */
    can_router_process_can(&f_press);
    hal_can_native_clear_sent_frame();
    can_router_process_can(&f_rel);

    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x167, sent.id);
    const uint8_t exp_p1[] = { 0x0A, 0x06, 0xFF, 0xFF, 0x7F, 0xFF, 0x00, 0x00 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_p1, sent.data, 8);
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_TRIP1, psa_car_config_get_trip_page_mask());

    /* 3. Repeat press/release -> advances to 0C 06 FF FF 7F FF 00 00 (Trip 2) */
    can_router_process_can(&f_press);
    hal_can_native_clear_sent_frame();
    can_router_process_can(&f_rel);

    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x167, sent.id);
    const uint8_t exp_p2[] = { 0x0C, 0x06, 0xFF, 0xFF, 0x7F, 0xFF, 0x00, 0x00 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_p2, sent.data, 8);
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_TRIP2, psa_car_config_get_trip_page_mask());

    /* 4. Repeat press/release -> wraps to 09 06 FF FF 7F FF 00 00 (Instant) */
    can_router_process_can(&f_press);
    hal_can_native_clear_sent_frame();
    can_router_process_can(&f_rel);

    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x167, sent.id);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_p0, sent.data, 8);
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_INSTANT, psa_car_config_get_trip_page_mask());
}

void test_peugeot_407_matrix_cluster_inactivity_timeout(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* Turn ignition ON */
    can_frame_t f_ign = { .id = PSA_CAN_ID_REVERSE_IGNITION, .dlc = 8, .data = { 0, 0, 0, 0, 0x01 } };
    can_router_process_can(&f_ign);

    /* First press from boot: Instantaneous (0x09) */
    psa_car_config_cycle_trip_page();
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_INSTANT, psa_car_config_get_trip_page_mask());

    /* Second press within 7s: Trip 1 (0x0A) */
    psa_car_config_cycle_trip_page();
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_TRIP1, psa_car_config_get_trip_page_mask());

    /* 69 ticks (6.9s): still on Trip 1 */
    for (int i = 0; i < 69; i++) {
        psa_car_config_periodic_100ms();
    }
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_TRIP1, psa_car_config_get_trip_page_mask());

    /* 70th tick (7.0s): automatically reverts to Idle (0x08 - zone 3 closed) */
    hal_can_native_clear_sent_frame();
    psa_car_config_periodic_100ms();
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_IDLE, psa_car_config_get_trip_page_mask());

    can_frame_t sent_idle;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent_idle));
    TEST_ASSERT_EQUAL_HEX32(0x167, sent_idle.id);
    const uint8_t exp_idle[] = { 0x08, 0x06, 0xFF, 0xFF, 0x7F, 0xFF, 0x00, 0x00 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_idle, sent_idle.data, 8);

    /* Press again after timeout: remembers last viewed (Trip 1) and advances to Trip 2 (0x0C) */
    hal_can_native_clear_sent_frame();
    psa_car_config_cycle_trip_page();
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_TRIP2, psa_car_config_get_trip_page_mask());
    can_frame_t history[4];
    size_t count = hal_can_native_get_sent_history(history, 4);
    TEST_ASSERT_TRUE(count >= 1);
    TEST_ASSERT_EQUAL_HEX32(0x167, history[0].id);
    const uint8_t exp_p2[] = { 0x0C, 0x06, 0xFF, 0xFF, 0x7F, 0xFF, 0x00, 0x00 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_p2, history[0].data, 8);

    /* Advance to Instantaneous (0x09) and verify it also times out to Idle (0x08) */
    psa_car_config_cycle_trip_page();
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_INSTANT, psa_car_config_get_trip_page_mask());

    for (int i = 0; i < 70; i++) {
        psa_car_config_periodic_100ms();
    }
    TEST_ASSERT_EQUAL_UINT8(PSA_MDF_TRIP_PAGE_IDLE, psa_car_config_get_trip_page_mask());
}

void test_peugeot_407_trip_reset_0x167(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* Turn ignition ON so periodic 100ms tick runs */
    can_frame_t f_ign = { .id = PSA_CAN_ID_REVERSE_IGNITION, .dlc = 8, .data = { 0, 0, 0, 0, 0x01 } };
    can_router_process_can(&f_ign);

    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL(HAL_STATUS_OK, psa_trip_send_reset(1));

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x167, sent.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x8A, sent.data[0]); /* 0x80 | 0x0A */
    TEST_ASSERT_EQUAL_HEX8(0x06, sent.data[1]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, sent.data[2]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, sent.data[3]);
    TEST_ASSERT_EQUAL_HEX8(0x7F, sent.data[4]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, sent.data[5]);

    /* Verify sustained 20-frame (2000 ms) burst: ticks 1..19 keep 0x8A, tick 20 clears reset bit to 0x0A */
    for (int t = 1; t <= 19; t++) {
        hal_can_native_clear_sent_frame();
        psa_car_config_periodic_100ms();
        TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
        TEST_ASSERT_EQUAL_HEX32(0x167, sent.id);
        TEST_ASSERT_EQUAL_HEX8(0x8A, sent.data[0]);
    }

    /* 20th tick clears reset bit (0x80) back to 0x0A (Trip 1 page) */
    hal_can_native_clear_sent_frame();
    psa_car_config_periodic_100ms();
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x167, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0x0A, sent.data[0]); /* Reset bit cleared, remains on Trip 1 page */

    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL(HAL_STATUS_OK, psa_trip_send_reset(2));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x167, sent.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x4C, sent.data[0]); /* 0x40 | 0x0C */
    TEST_ASSERT_EQUAL_HEX8(0x06, sent.data[1]);
}

/* --------------------------------------------------------------------------
 * Climate Control Downlink (0x1ED / 0x1E3) Tests
 * -------------------------------------------------------------------------- */

void test_peugeot_407_clim_1ed_ac_on_to_off(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* 1. Climate ECU status 0x1E3 arrives: A/C ON, Mono Mode (1C 30 0B 0B 00 00 07) */
    const uint8_t can_1e3[] = { 0x1C, 0x30, 0x0B, 0x0B, 0x00, 0x00, 0x07 };
    can_frame_t frame_1e3 = { .id = 0x1E3, .dlc = 7 };
    memcpy(frame_1e3.data, can_1e3, 7);
    can_router_process_can(&frame_1e3);

    /* Assert state synced from 0x1E3: Dual bit cleared (Mono), A/C OFF bit cleared (A/C ON) -> 0x00 */
    TEST_ASSERT_EQUAL_HEX8(0x00, psa_clim_get_1ed_state());

    /* 2. HU Downlink: User toggles A/C to OFF (Cmd 0x3B, setting 0x02, val 0) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x02, 0x00));

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x1ED, sent.id);
    TEST_ASSERT_EQUAL_UINT8(1, sent.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x08, sent.data[0]); /* Bit 3 set (A/C OFF) */
    TEST_ASSERT_EQUAL_HEX8(0x08, psa_clim_get_1ed_state());

    /* 3. Turn ignition ON to verify subsequent periodic 500ms transmission */
    can_frame_t f_ign = { .id = PSA_CAN_ID_REVERSE_IGNITION, .dlc = 8, .data = { 0, 0, 0, 0, 0x01 } };
    can_router_process_can(&f_ign);
    hal_can_native_clear_sent_frame();

    /* 5 ticks (500 ms): ticks 1..4 send 0x167; tick 5 sends 0x0DF, 0x1ED, 0x15B, 0x167 */
    for (int i = 0; i < 4; i++) {
        psa_car_config_periodic_100ms();
    }
    hal_can_native_clear_sent_frame();
    psa_car_config_periodic_100ms();

    can_frame_t history[4];
    size_t count = hal_can_native_get_sent_history(history, 4);
    TEST_ASSERT_EQUAL_UINT32(4, count);
    TEST_ASSERT_EQUAL_HEX32(0x0DF, history[0].id);
    TEST_ASSERT_EQUAL_HEX32(0x1ED, history[1].id);
    TEST_ASSERT_EQUAL_HEX32(0x15B, history[2].id);
    TEST_ASSERT_EQUAL_HEX32(0x167, history[3].id);
    TEST_ASSERT_EQUAL_HEX8(0x08, history[1].data[0]); /* Maintained in periodic loop */
}

void test_peugeot_407_clim_1ed_ac_off_to_on(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* 1. Climate ECU status 0x1E3 arrives: A/C OFF, Mono Mode (54 30 0B 0B 00 00 07) */
    const uint8_t can_1e3[] = { 0x54, 0x30, 0x0B, 0x0B, 0x00, 0x00, 0x07 };
    can_frame_t frame_1e3 = { .id = 0x1E3, .dlc = 7 };
    memcpy(frame_1e3.data, can_1e3, 7);
    can_router_process_can(&frame_1e3);

    /* Assert state synced: bit 3 set (0x08) */
    TEST_ASSERT_EQUAL_HEX8(0x08, psa_clim_get_1ed_state());

    /* 2. HU Downlink: User toggles A/C to ON (Cmd 0x3B, setting 0x02, val 1) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x02, 0x01));

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x1ED, sent.id);
    TEST_ASSERT_EQUAL_UINT8(1, sent.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[0]); /* Bit 3 cleared (A/C ON) */
    TEST_ASSERT_EQUAL_HEX8(0x00, psa_clim_get_1ed_state());
}

void test_peugeot_407_clim_1ed_dual_to_mono(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* 1. Climate ECU status 0x1E3 arrives: A/C ON, Dual Mode with distinct L/R temps (1D 30 0B 0F 00 00 07) */
    const uint8_t can_1e3[] = { 0x1D, 0x30, 0x0B, 0x0F, 0x00, 0x00, 0x07 };
    can_frame_t frame_1e3 = { .id = 0x1E3, .dlc = 7 };
    memcpy(frame_1e3.data, can_1e3, 7);
    can_router_process_can(&frame_1e3);

    TEST_ASSERT_EQUAL_HEX8(0x10, psa_clim_get_1ed_state());

    /* 2. HU Downlink: Command Mono / Sync via Cmd 0x3B setting 0x0F val 1 */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x0F, 0x01));

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x1ED, sent.id);
    TEST_ASSERT_EQUAL_UINT8(1, sent.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[0]); /* Bit 4 cleared (Mono) */
    TEST_ASSERT_EQUAL_HEX8(0x00, psa_clim_get_1ed_state());

    /* Also verify Cmd 0x7D setting 0x24 val 1 (Mono) after commanding Dual (val 0) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x0F, 0x00)); /* Set to Dual */
    TEST_ASSERT_EQUAL_HEX8(0x10, psa_clim_get_1ed_state());
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x24, 0x01)); /* Set to Mono */
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, psa_clim_get_1ed_state());
}

void test_peugeot_407_clim_1ed_mono_to_dual(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* 1. Climate ECU status 0x1E3 arrives: A/C ON, Mono Mode (1C 30 0B 0B 00 00 07) */
    const uint8_t can_1e3[] = { 0x1C, 0x30, 0x0B, 0x0B, 0x00, 0x00, 0x07 };
    can_frame_t frame_1e3 = { .id = 0x1E3, .dlc = 7 };
    memcpy(frame_1e3.data, can_1e3, 7);
    can_router_process_can(&frame_1e3);

    TEST_ASSERT_EQUAL_HEX8(0x00, psa_clim_get_1ed_state());

    /* 2. HU Downlink: Command Dual via Cmd 0x3B setting 0x0F val 0 */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x0F, 0x00));

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x1ED, sent.id);
    TEST_ASSERT_EQUAL_UINT8(1, sent.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x10, sent.data[0]); /* Bit 4 set (Dual) */
    TEST_ASSERT_EQUAL_HEX8(0x10, psa_clim_get_1ed_state());
}

void test_peugeot_407_clim_1ed_combined_state_preservation(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* Initial state: A/C ON, Mono/Sync mode (0x00) */
    can_frame_t sent;
    TEST_ASSERT_EQUAL_HEX8(0x00, psa_clim_get_1ed_state());

    /* Turn A/C OFF (val 0) -> Bit 3 set, Bit 4 preserved (Mono) -> 0x08 */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x02, 0x00));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x08, sent.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x08, psa_clim_get_1ed_state());

    /* Turn Mono to Dual (val 0) -> Bit 4 set, Bit 3 preserved (A/C OFF) -> 0x18 */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x0F, 0x00));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x18, sent.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x18, psa_clim_get_1ed_state());

    /* Turn Dual to Mono (val 1) -> Bit 4 cleared, Bit 3 preserved -> 0x08 */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x0F, 0x01));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x08, sent.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x08, psa_clim_get_1ed_state());

    /* Turn A/C back ON (val 1) -> Bit 3 cleared, Bit 4 preserved -> 0x00 */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x02, 0x01));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, psa_clim_get_1ed_state());

    /* Turn Mono to Dual (val 0) -> Bit 4 set, Bit 3 preserved -> 0x10 */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x0F, 0x00));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x10, sent.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x10, psa_clim_get_1ed_state());

    /* Test Raise Cmd 0x8A setting 0x02 (A/C toggle) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x8A, 0x02, 0xFF));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x18, sent.data[0]); /* 0x10 ^ 0x08 = 0x18 */

    /* Test Raise Cmd 0x8A setting 0x0B (Dual toggle) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x8A, 0x0B, 0xFF));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x08, sent.data[0]); /* 0x18 ^ 0x10 = 0x08 */
}

void test_peugeot_407_clim_1ed_boot_defaults_mono_when_zones_match(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* 1. Cold boot defaults to Mono/Sync + A/C ON (0x00) */
    TEST_ASSERT_EQUAL_HEX8(0x00, psa_clim_get_1ed_state());

    /* 2. Boot-time 0x1E3 reports Dual (B0[0]=1) but identical L/R temp (0x0B) & airflow (0x00) */
    const uint8_t can_1e3_dual_same[] = { 0x1D, 0x30, 0x0B, 0x0B, 0x00, 0x00, 0x07 };
    can_frame_t frame_1e3 = { .id = 0x1E3, .dlc = 7 };
    memcpy(frame_1e3.data, can_1e3_dual_same, 7);
    can_router_process_can(&frame_1e3);

    /* Must stay Mono (0x00) instead of latching Dual (0x10) */
    TEST_ASSERT_EQUAL_HEX8(0x00, psa_clim_get_1ed_state());

    /* 3. Explicit user Dual toggle (0x3B 0x0F val=0) switches to Dual (0x10) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x0F, 0x00));
    TEST_ASSERT_EQUAL_HEX8(0x10, psa_clim_get_1ed_state());

    /* 4. Re-init and verify A/C OFF is still synced while Dual stays Mono when zones match */
    setUp_peugeot_407_car_config();
    can_router_init();
    const uint8_t can_1e3_ac_off_same[] = { 0x5D, 0x30, 0x0B, 0x0B, 0x20, 0x20, 0x07 };
    memcpy(frame_1e3.data, can_1e3_ac_off_same, 7);
    can_router_process_can(&frame_1e3);
    TEST_ASSERT_EQUAL_HEX8(0x08, psa_clim_get_1ed_state());
}

/* Auto Light (Cmd 0x7D ID 0x17 -> 0x15B B2.4) and 0x260 -> 0x79 B3[4] roundtrip */
void test_peugeot_407_car_config_auto_light_0x7d_0x17_roundtrip(void) {
    setUp_peugeot_407_car_config();
    can_router_init();
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);

    /* Seed BSI Profile 1 with Auto Light ON (B2 = 0xB1: directional=1, FMH=1/15s, auto_light=1) */
    const uint8_t bsi_on[8] = { 0x01, 0x03, 0xB1, 0x40, 0x00, 0xD0, 0x00, 0x10 };
    psa_car_config_update_from_bsi(bsi_on, 8);

    /* 1. HU Downlink OFF: 5A A5 02 7D 17 00 95 */
    hal_can_native_clear_sent_frame();
    const uint8_t hu_off[] = { 0x5A, 0xA5, 0x02, 0x7D, 0x17, 0x00, 0x95 };
    for (size_t i = 0; i < sizeof(hu_off); i++) {
        hu_protocol_feed_byte(hu_off[i]);
    }

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x01, sent.data[0]);
    TEST_ASSERT_EQUAL_HEX8(0xA1, sent.data[2]); /* Bit 4 cleared; directional (0x80) & FMH (0x21) preserved */

    /* Feed BSI 0x260 echo -> verify 0x79 B3[4] = 0 and 0x76 B0[4] = 0 */
    vehicle_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    psa_decode_config_0x260(&cfg, sent.data, 8);
    TEST_ASSERT_FALSE(cfg.auto_lighting_enabled);

    uint8_t out[16];
    TEST_ASSERT_EQUAL_UINT32(13, build_hiworld_central_state2(&cfg, NULL, out, sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8(0x00, out[7] & 0x10);
    TEST_ASSERT_EQUAL_UINT32(7, build_hiworld_central_state1(&cfg, out, sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8(0x00, out[4] & 0x10);

    /* 2. HU Downlink ON: 5A A5 02 7D 17 01 96 */
    hal_can_native_clear_sent_frame();
    const uint8_t hu_on[] = { 0x5A, 0xA5, 0x02, 0x7D, 0x17, 0x01, 0x96 };
    for (size_t i = 0; i < sizeof(hu_on); i++) {
        hu_protocol_feed_byte(hu_on[i]);
    }

    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0xB1, sent.data[2]); /* Bit 4 set */

    psa_decode_config_0x260(&cfg, sent.data, 8);
    TEST_ASSERT_TRUE(cfg.auto_lighting_enabled);
    TEST_ASSERT_EQUAL_UINT32(13, build_hiworld_central_state2(&cfg, NULL, out, sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8(0x10, out[7] & 0x10);
}

/* Adaptive / Directional Headlights (Cmd 0x7B ID 0x26 & legacy 0x7D ID 0x02 -> 0x15B B2.7) and 0x260 -> 0x79 B6[3] */
void test_peugeot_407_car_config_adaptive_headlights_0x7b_0x26_roundtrip(void) {
    setUp_peugeot_407_car_config();
    can_router_init();
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);

    const uint8_t bsi_on[8] = { 0x01, 0x03, 0xB1, 0x40, 0x00, 0xD0, 0x00, 0x10 };
    psa_car_config_update_from_bsi(bsi_on, 8);

    /* 1. HU Downlink OFF: 5A A5 02 7B 26 00 A2 */
    hal_can_native_clear_sent_frame();
    const uint8_t hu_off[] = { 0x5A, 0xA5, 0x02, 0x7B, 0x26, 0x00, 0xA2 };
    for (size_t i = 0; i < sizeof(hu_off); i++) {
        hu_protocol_feed_byte(hu_off[i]);
    }

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x31, sent.data[2]); /* Bit 7 cleared; FMH (0x21) & auto_light (0x10) preserved */

    vehicle_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    psa_decode_config_0x260(&cfg, sent.data, 8);
    TEST_ASSERT_FALSE(cfg.directional_headlights);

    vehicle_state_t st;
    memset(&st, 0, sizeof(st));
    st.climate.dual_mode = false; /* Mono -> B6[1] = 0x02 */

    uint8_t out[16];
    TEST_ASSERT_EQUAL_UINT32(13, build_hiworld_central_state2(&cfg, &st, out, sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8(0x02, out[10]); /* B6[3] = 0, B6[1] = 1 */

    /* 2. HU Downlink ON: 5A A5 02 7B 26 01 A3 */
    hal_can_native_clear_sent_frame();
    const uint8_t hu_on[] = { 0x5A, 0xA5, 0x02, 0x7B, 0x26, 0x01, 0xA3 };
    for (size_t i = 0; i < sizeof(hu_on); i++) {
        hu_protocol_feed_byte(hu_on[i]);
    }

    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0xB1, sent.data[2]); /* Bit 7 set */

    psa_decode_config_0x260(&cfg, sent.data, 8);
    TEST_ASSERT_TRUE(cfg.directional_headlights);
    TEST_ASSERT_EQUAL_UINT32(13, build_hiworld_central_state2(&cfg, &st, out, sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8(0x0A, out[10]); /* B6[3] = 1 (0x08) | B6[1] = 1 (0x02) */

    /* 3. Legacy 0x7D ID 0x02 compatibility preserved */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x02, 0x00));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0x31, sent.data[2]);
}

/* Follow-Me-Home (Cmd 0x7B ID 0x06 val 0..3 -> 0x15B -> 0x260 -> 0x76 B1[1:0]) & 0x361 isolation */
void test_peugeot_407_car_config_fmh_0x7b_0x06_all_values_roundtrip(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* Cold-boot B2 = 0x00 -> exact verified values 0x00, 0x21, 0x22, 0x24 */
    const uint8_t expected_b2[4] = { 0x00, 0x21, 0x22, 0x24 }; /* 0=OFF, 1=15s, 2=30s, 3=60s */
    const uint8_t expected_sec[4] = { 0, 15, 30, 60 };

    for (uint8_t val = 0; val <= 3; val++) {
        hal_can_native_clear_sent_frame();
        TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x06, val));

        can_frame_t sent;
        TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
        TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
        TEST_ASSERT_EQUAL_UINT8(8, sent.dlc);
        TEST_ASSERT_EQUAL_HEX8(0x01, sent.data[0]);
        TEST_ASSERT_EQUAL_HEX8(expected_b2[val], sent.data[2]);

        /* Echo 0x15B payload back as BSI 0x260 Profile 1 -> verify 0x76 B1[1:0] == val */
        vehicle_config_t cfg;
        memset(&cfg, 0, sizeof(cfg));
        psa_decode_config_0x260(&cfg, sent.data, 8);
        TEST_ASSERT_EQUAL(val != 0, cfg.follow_me_home);
        TEST_ASSERT_EQUAL_UINT8(expected_sec[val], cfg.follow_me_home_sec);

        uint8_t out[16];
        TEST_ASSERT_EQUAL_UINT32(7, build_hiworld_central_state1(&cfg, out, sizeof(out)));
        TEST_ASSERT_EQUAL_HEX8(val, out[5] & 0x03);
    }

    /* Verify 0x361 only updates feature enables and never injects 0x361 or mutates active state */
    hal_can_native_clear_sent_frame();
    const uint8_t can_361[6] = { 0x01, 0x01, 0x00, 0x00, 0x00, 0x00 };
    can_frame_t f361 = { .id = 0x361, .dlc = 6 };
    memcpy(f361.data, can_361, 6);
    can_router_process_can(&f361);

    can_frame_t sent;
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));
}

/* Ambiance Lighting (Cmd 0x7B ID 0x0A -> B3[7]) must never clobber FMH B2[3:0] */
void test_peugeot_407_car_config_ambiance_b3_7_no_fmh_clobber(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* Seed BSI Profile 1 with FMH 60s (B2=0xB4) and DRL ON (B3=0x40), Ambiance OFF */
    const uint8_t bsi_seed[8] = { 0x01, 0x03, 0xB4, 0x40, 0x00, 0xD0, 0x00, 0x10 };
    psa_car_config_update_from_bsi(bsi_seed, 8);

    /* Toggle Ambiance ON with val=0x8C -> B3[7] set, B2 untouched (still 0xB4) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x0A, 0x8C));
    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0xB4, sent.data[2]);
    TEST_ASSERT_EQUAL_HEX8(0xC0, sent.data[3]); /* B3[7] Ambiance | B3[6] DRL */

    vehicle_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    psa_decode_config_0x260(&cfg, sent.data, 8);
    TEST_ASSERT_EQUAL_UINT8(1, cfg.ambient_lighting_level);
    TEST_ASSERT_EQUAL_UINT8(60, cfg.follow_me_home_sec);

    uint8_t out[16];
    TEST_ASSERT_EQUAL_UINT32(7, build_hiworld_central_state1(&cfg, out, sizeof(out)));
    TEST_ASSERT_TRUE((out[4] & 0x08) != 0); /* Cmd 0x76 B0[3] Ambient active */

    /* Toggle Ambiance OFF with val=0x00 -> B3[7] cleared, B2 still 0xB4, B3[6] preserved */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x0A, 0x00));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0xB4, sent.data[2]);
    TEST_ASSERT_EQUAL_HEX8(0x40, sent.data[3]);
}

/* Door Locks & Boot Lock (B1[7], B1[5], B1[4]) roundtrip without touching B4 or B5[7] */
void test_peugeot_407_car_config_door_boot_b1_roundtrip(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    const uint8_t bsi_seed[8] = { 0x01, 0x03, 0xB1, 0x40, 0x00, 0xD0, 0x00, 0x10 };
    psa_car_config_update_from_bsi(bsi_seed, 8);

    /* Enable Selective Unlock (B1[7]), Boot Permanent Lock (B1[5]), Auto Door Lock (B1[4]) */
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x04, 1));
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x01, 1));
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x0C, 1));

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0xB3, sent.data[1]); /* 0x80 | 0x20 | 0x10 | 0x03 */
    TEST_ASSERT_EQUAL_HEX8(0x00, sent.data[4]); /* B4 unused by RT4 */
    TEST_ASSERT_EQUAL_HEX8(0xD0, sent.data[5]); /* B5 untouched */

    vehicle_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    psa_decode_config_0x260(&cfg, sent.data, 8);
    TEST_ASSERT_TRUE(cfg.selective_boot_unlock);
    TEST_ASSERT_TRUE(cfg.motorized_tailgate);
    TEST_ASSERT_TRUE(cfg.auto_door_lock);
    TEST_ASSERT_TRUE(cfg.parking_radar_enabled);

    /* Disable all three and confirm B1 returns to 0x03 */
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x04, 0));
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x01, 0));
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x0C, 0));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX8(0x03, sent.data[1]);
}

/* Physical MDF presence & 0x361 B0[3] config inhibit guards + 0x260 B0[2:0] validation */
void test_peugeot_407_car_config_mdf_and_inhibit_guards(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* 1. Invalid 0x260 B0 (bit 2 set = 0x05 or 0x07) must not validate s_bsi_profile1_valid */
    const uint8_t bsi_invalid[8] = { 0x05, 0x03, 0xB1, 0x40, 0x00, 0xD0, 0x00, 0x10 };
    psa_car_config_update_from_bsi(bsi_invalid, 8);
    TEST_ASSERT_FALSE(psa_car_config_is_cached_valid());

    /* 2. BSI profile-change inhibit (0x361 B0[3] = 0x08, real-car 09 01 11 40 10 10):
     *    RT4 SW 8.31 confirms INHIB_CHGT_PROFIL gates Driver Profile Switch (0x7D 0x0B) ONLY,
     *    never individual personalization toggles (0x7B/0x7D) or HVAC 0x1ED (0x3B/0x7D 0x24). */
    const uint8_t can_361_inhibit[6] = { 0x09, 0x01, 0x11, 0x40, 0x10, 0x10 };
    psa_decode_config_0x361(can_361_inhibit, 6);
    can_frame_t sent;

    /* Individual setting toggles MUST succeed with 0x15B B0=0x01 (B0[2]=0 valid) */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7B, 0x05, 1));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0x01, sent.data[0]);
    TEST_ASSERT_TRUE((sent.data[3] & 0x40U) != 0);

    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x17, 1));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    TEST_ASSERT_EQUAL_HEX8(0x01, sent.data[0]);
    TEST_ASSERT_TRUE((sent.data[2] & 0x10U) != 0);

    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x3B, 0x0F, 0));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x1ED, sent.id);

    /* Driver Profile Switch (0x7D 0x0B) MUST be blocked while 0x361 B0[3]=1 */
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_ERROR, psa_car_config_apply_downlink(0x7D, 0x0B, 1));
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));

    /* Clear inhibit (0x361 B0[3]=0) -> Driver Profile Switch succeeds with B0=0x06 (B0[2]=1) & B1..B7=0 */
    const uint8_t can_361_ok[6] = { 0x01, 0x01, 0x11, 0x40, 0x10, 0x10 };
    psa_decode_config_0x361(can_361_ok, 6);
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_OK, psa_car_config_apply_downlink(0x7D, 0x0B, 1));
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(0x15B, sent.id);
    const uint8_t exp_prof2[8] = { 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_prof2, sent.data, 8);

    /* 3. Physical MDF present (0x525 seen) blocks downlink immediately */
    can_frame_t frame_525 = { .id = PSA_CAN_ID_MDF_DIAG_525, .dlc = 8, .data = { 0x00, 0x88, 0x40 } };
    can_router_process_can(&frame_525);
    TEST_ASSERT_TRUE(psa_car_config_is_mdf_present());
    hal_can_native_clear_sent_frame();
    TEST_ASSERT_EQUAL_INT(HAL_STATUS_ERROR, psa_car_config_apply_downlink(0x7B, 0x05, 0));
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));
}

/* Virtual MDF 0x0DF B2 Bit 5 (0x20) RD4 Audio/DSP Popup Acknowledge */
void test_peugeot_407_virtual_mdf_0x0df_audio_menu_ack(void) {
    setUp_peugeot_407_car_config();
    can_router_init();

    /* Bring ignition ON via 0x036 so Virtual MDF is active */
    can_frame_t f_ign = { .id = PSA_CAN_ID_REVERSE_IGNITION, .dlc = 8, .data = { 0x0E, 0x00, 0x00, 0x0F, 0x01, 0x00, 0x00, 0xA0 } };
    can_router_process_can(&f_ign);
    hal_can_native_clear_sent_frame();

    /* 1. RD4 opens Treble menu (0x1E5 B4 Bit 7 = 0x80): immediate 0x0DF 10 00 70 */
    can_frame_t f_1e5 = { .id = PSA_CAN_ID_RD4_AUDIO_SETTINGS, .dlc = 7, .data = { 0x3F, 0x42, 0x3F, 0x3F, 0xBF, 0x40, 0x0F } };
    can_router_process_can(&f_1e5);

    can_frame_t sent;
    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(PSA_CAN_ID_MDF_STATUS_0DF, sent.id);
    TEST_ASSERT_EQUAL_UINT8(3, sent.dlc);
    const uint8_t exp_active[3] = { 0x10, 0x00, 0x70 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_active, sent.data, 3);

    /* 500 ms periodic tick also holds 0x0DF = 10 00 70 */
    hal_can_native_clear_sent_frame();
    for (int i = 0; i < 5; i++) {
        psa_car_config_periodic_100ms();
    }
    can_frame_t history[8];
    size_t count = hal_can_native_get_sent_history(history, 8);
    bool found_0df_70 = false;
    for (size_t i = 0; i < count; i++) {
        if (history[i].id == PSA_CAN_ID_MDF_STATUS_0DF) {
            TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_active, history[i].data, 3);
            found_0df_70 = true;
        }
    }
    TEST_ASSERT_TRUE(found_0df_70);

    /* 2. RD4 closes menu (0x1E5 active bits cleared): immediate 0x0DF 10 00 50 */
    hal_can_native_clear_sent_frame();
    f_1e5.data[4] = 0x3F;
    can_router_process_can(&f_1e5);

    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent));
    TEST_ASSERT_EQUAL_HEX32(PSA_CAN_ID_MDF_STATUS_0DF, sent.id);
    const uint8_t exp_idle[3] = { 0x10, 0x00, 0x50 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(exp_idle, sent.data, 3);

    /* 3. Physical MDF present suppresses event-driven 0x0DF */
    can_frame_t f_525 = { .id = PSA_CAN_ID_MDF_DIAG_525, .dlc = 8, .data = { 0x05, 0x00, 0x00, 0x00, 0x00, 0xCC, 0x00, 0x00 } };
    can_router_process_can(&f_525);
    hal_can_native_clear_sent_frame();
    f_1e5.data[4] = 0xBF;
    can_router_process_can(&f_1e5);
    TEST_ASSERT_FALSE(hal_can_native_get_last_sent_frame(&sent));
}
