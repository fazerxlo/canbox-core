#include "unity.h"
#include "protocols/proto_hiworld.h"
#include "protocols/hiworld_connection.h"
#include "protocols/hiworld_car_mapping.h"
#include "core/canbox_version.h"
#include "hal/hal_can.h"
#include <string.h>

static hiworld_packet_t s_last_packet;
static int s_rx_call_count = 0;

static uint8_t s_mock_uart_tx_buf[256];
static size_t s_mock_uart_tx_len = 0;
static uint8_t s_mock_last_model_id = 0;
static uint32_t s_mock_last_baud = 0;

static can_frame_t s_mock_last_can_frame;
static bool s_mock_can_frame_sent = false;

static void mock_can_tx(const can_frame_t *frame) {
    if (frame) {
        s_mock_last_can_frame = *frame;
        s_mock_can_frame_sent = true;
    }
}

static void mock_uart_tx(const uint8_t *buf, size_t len) {
    if (len <= sizeof(s_mock_uart_tx_buf) - s_mock_uart_tx_len) {
        memcpy(&s_mock_uart_tx_buf[s_mock_uart_tx_len], buf, len);
        s_mock_uart_tx_len += len;
    }
}

static void mock_can_config(uint8_t car_model_id, uint32_t baud_rate) {
    s_mock_last_model_id = car_model_id;
    s_mock_last_baud = baud_rate;
}

static void test_hiworld_rx_callback(const hiworld_packet_t *packet) {
    s_rx_call_count++;
    s_last_packet = *packet;
}

void setUp_hiworld(void) {
    s_rx_call_count = 0;
    s_mock_uart_tx_len = 0;
    s_mock_last_model_id = 0;
    s_mock_last_baud = 0;
    s_mock_can_frame_sent = false;
    memset(&s_last_packet, 0, sizeof(s_last_packet));
    memset(s_mock_uart_tx_buf, 0, sizeof(s_mock_uart_tx_buf));
    memset(&s_mock_last_can_frame, 0, sizeof(s_mock_last_can_frame));
    proto_hiworld_init(test_hiworld_rx_callback);
}

void test_hiworld_serialize_valid_packet(void) {
    const uint8_t payload[] = { 0x01, 0x01 };
    uint8_t out[16];

    /* Payload len = 2, Cmd = 0x11, CS = (0x02 + 0x11 + 0x01 + 0x01 - 1) & 0xFF = 0x14 */
    size_t written = proto_hiworld_serialize(0x11, payload, sizeof(payload), out, sizeof(out));

    TEST_ASSERT_EQUAL_UINT32(7, written);
    TEST_ASSERT_EQUAL_HEX8(HIWORLD_SYNC_1, out[0]);
    TEST_ASSERT_EQUAL_HEX8(HIWORLD_SYNC_2, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x02, out[2]);
    TEST_ASSERT_EQUAL_HEX8(0x11, out[3]);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, &out[4], 2);
    TEST_ASSERT_EQUAL_HEX8(0x14, out[6]);
}

void test_hiworld_parse_valid_stream(void) {
    /* 0x5A 0xA5, Len: 1, Cmd: 0x21, Payload: 0x05, CS: (1 + 0x21 + 0x05 - 1) = 0x26 */
    const uint8_t stream[] = { 0x5A, 0xA5, 0x01, 0x21, 0x05, 0x26 };

    for (size_t i = 0; i < sizeof(stream); i++) {
        proto_hiworld_feed_byte(stream[i]);
    }

    TEST_ASSERT_EQUAL_INT(1, s_rx_call_count);
    TEST_ASSERT_EQUAL_HEX8(0x21, s_last_packet.cmd);
    TEST_ASSERT_EQUAL_HEX8(1, s_last_packet.payload_len);
    TEST_ASSERT_EQUAL_HEX8(0x05, s_last_packet.payload[0]);
}

void test_hiworld_reject_bad_checksum(void) {
    const uint8_t stream[] = { 0x5A, 0xA5, 0x01, 0x21, 0x05, 0xFF };

    for (size_t i = 0; i < sizeof(stream); i++) {
        proto_hiworld_feed_byte(stream[i]);
    }

    TEST_ASSERT_EQUAL_INT(0, s_rx_call_count);
}

void test_hiworld_resync_after_false_sync1(void) {
    /* Extra 0x5A byte before real header: 5A 5A A5 00 FF FE (CS = (0 + 0xFF - 1) = 0xFE) */
    const uint8_t stream[] = { 0x5A, 0x5A, 0xA5, 0x00, 0xFF, 0xFE };

    for (size_t i = 0; i < sizeof(stream); i++) {
        proto_hiworld_feed_byte(stream[i]);
    }

    TEST_ASSERT_EQUAL_INT(1, s_rx_call_count);
    TEST_ASSERT_EQUAL_HEX8(0xFF, s_last_packet.cmd);
    TEST_ASSERT_EQUAL_HEX8(0, s_last_packet.payload_len);
}

/* Vector 1: Headunit Sets Vehicle Model to Peugeot 407 (Model 34 / 0x22) */
void test_hiworld_verification_vector_1_car_type_set(void) {
    hiworld_connection_ctx_t ctx;
    hiworld_conn_init(&ctx, "HW_PSA_V2.04", mock_uart_tx, mock_can_config);

    TEST_ASSERT_EQUAL_INT(HIWORLD_LINK_WAIT_MODEL, ctx.state);

    /* Downlink: 5A A5 02 24 22 00 47 */
    const uint8_t stream[] = { 0x5A, 0xA5, 0x02, 0x24, 0x22, 0x00, 0x47 };
    for (size_t i = 0; i < sizeof(stream); i++) {
        hiworld_conn_process_rx_byte(&ctx, stream[i]);
    }

    TEST_ASSERT_EQUAL_INT(HIWORLD_LINK_ACTIVE, ctx.state);
    TEST_ASSERT_EQUAL_HEX8(0x22, ctx.car_model_id);
    TEST_ASSERT_EQUAL_HEX8(0x00, ctx.car_variant);
    TEST_ASSERT_EQUAL_HEX8(34, s_mock_last_model_id);
    TEST_ASSERT_EQUAL_UINT32(125000, s_mock_last_baud);
    TEST_ASSERT_EQUAL_INT(VEHICLE_PROFILE_PSA_2004, vehicle_profile_get_active()->id);
}

/* Vector 2: CAN Box Acknowledges and Transmits Firmware Version */
void test_hiworld_verification_vector_2_version_report(void) {
    uint8_t frame[32];
    const char *ver_str = "HW_PSA_V2.0";
    size_t len = hiworld_conn_build_frame(HIWORLD_CMD_VERSION_REPORT, (const uint8_t *)ver_str, (uint8_t)strlen(ver_str), frame, sizeof(frame));

    /* CS = (11 + 0xF0 + 'H' + 'W' + '_' + 'P' + 'S' + 'A' + '_' + 'V' + '2' + '.' + '0' - 1) & 0xFF = 0x21 */
    const uint8_t expected[] = { 0x5A, 0xA5, 0x0B, 0xF0, 0x48, 0x57, 0x5F, 0x50, 0x53, 0x41, 0x5F, 0x56, 0x32, 0x2E, 0x30, 0x21 };

    TEST_ASSERT_EQUAL_UINT32(sizeof(expected), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, frame, sizeof(expected));
}

/* Vector 3: CAN Box Broadcasts Feature Enable Bitmasks */
void test_hiworld_verification_vector_3_feature_enables(void) {
    uint8_t frame1[16];
    uint8_t feat1[2] = { 0xFF, 0xFF };
    size_t len1 = hiworld_conn_build_frame(HIWORLD_CMD_FEATURE_ENABLE1, feat1, sizeof(feat1), frame1, sizeof(frame1));

    /* CS1 = (0x02 + 0x71 + 0xFF + 0xFF - 1) & 0xFF = 0x70 */
    const uint8_t expected1[] = { 0x5A, 0xA5, 0x02, 0x71, 0xFF, 0xFF, 0x70 };
    TEST_ASSERT_EQUAL_UINT32(sizeof(expected1), len1);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected1, frame1, sizeof(expected1));

    uint8_t frame2[16];
    uint8_t feat2[2] = { 0xFB, 0xFF };
    size_t len2 = hiworld_conn_build_frame(HIWORLD_CMD_FEATURE_ENABLE2, feat2, sizeof(feat2), frame2, sizeof(frame2));

    /* CS2 = (0x02 + 0x72 + 0xFB + 0xFF - 1) & 0xFF = 0x6D */
    const uint8_t expected2[] = { 0x5A, 0xA5, 0x02, 0x72, 0xFB, 0xFF, 0x6D };
    TEST_ASSERT_EQUAL_UINT32(sizeof(expected2), len2);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected2, frame2, sizeof(expected2));
}

/* Vector 4: Headunit Synchronizes GPS Clock (22 Sept 2026, 15:30, 24H) */
void test_hiworld_verification_vector_4_gps_time_sync(void) {
    hiworld_connection_ctx_t ctx;
    hiworld_conn_init(&ctx, "HW_PSA_V2.04", mock_uart_tx, mock_can_config);
    ctx.can_tx = mock_can_tx;

    /* Downlink: 5A A5 06 CB 1A 09 16 0F 1E 01 37 */
    /* CS = (0x06 + 0xCB + 0x1A + 0x09 + 0x16 + 0x0F + 0x1E + 0x01 - 1) & 0xFF = 0x37 */
    const uint8_t stream[] = { 0x5A, 0xA5, 0x06, 0xCB, 0x1A, 0x09, 0x16, 0x0F, 0x1E, 0x01, 0x37 };
    for (size_t i = 0; i < sizeof(stream); i++) {
        hiworld_conn_process_rx_byte(&ctx, stream[i]);
    }

    TEST_ASSERT_TRUE(s_mock_can_frame_sent);
    TEST_ASSERT_EQUAL_HEX32(0x228, s_mock_last_can_frame.id);
    TEST_ASSERT_EQUAL_UINT8(8, s_mock_last_can_frame.dlc);

    /* Expected PSA CAN ID 0x228 payload: [Hour=0x0F, Min=0x1E, Day=0x16, Month=0x09, Year=0x1A, 0, 0, 0] */
    const uint8_t expected_can[8] = { 0x0F, 0x1E, 0x16, 0x09, 0x1A, 0x00, 0x00, 0x00 };
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_can, s_mock_last_can_frame.data, 8);
}

void test_hiworld_connection_periodic_ping(void) {
    hiworld_connection_ctx_t ctx;
    hiworld_conn_init(&ctx, "HW_TEST", mock_uart_tx, mock_can_config);

    TEST_ASSERT_EQUAL_INT(HIWORLD_LINK_WAIT_MODEL, ctx.state);
    s_mock_uart_tx_len = 0;

    /* No ping before 1000ms */
    hiworld_conn_task_periodic(&ctx, 500);
    TEST_ASSERT_EQUAL_UINT32(0, s_mock_uart_tx_len);

    /* Periodic ping triggered at 1000ms */
    hiworld_conn_task_periodic(&ctx, 1000);
    TEST_ASSERT_TRUE(s_mock_uart_tx_len > 0);

    /* Check that reported packet is Cmd 0xF0 */
    TEST_ASSERT_EQUAL_HEX8(HIWORLD_SOF1, s_mock_uart_tx_buf[0]);
    TEST_ASSERT_EQUAL_HEX8(HIWORLD_SOF2, s_mock_uart_tx_buf[1]);
    TEST_ASSERT_EQUAL_HEX8(HIWORLD_CMD_VERSION_REPORT, s_mock_uart_tx_buf[3]);
}

void test_hiworld_car_mapping_lookup(void) {
    vehicle_profile_id_t profile;

    TEST_ASSERT_TRUE(hiworld_car_mapping_get_profile(HIWORLD_CAR_MODEL_PEUGEOT_407_06, &profile));
    TEST_ASSERT_EQUAL_INT(VEHICLE_PROFILE_PSA_2004, profile);
    TEST_ASSERT_EQUAL_UINT32(125000, hiworld_car_mapping_get_baud_rate(HIWORLD_CAR_MODEL_PEUGEOT_407_06));

    TEST_ASSERT_TRUE(hiworld_car_mapping_get_profile(HIWORLD_CAR_MODEL_PEUGEOT_308S_408_14, &profile));
    TEST_ASSERT_EQUAL_INT(VEHICLE_PROFILE_PSA_2004, profile);
    TEST_ASSERT_EQUAL_UINT32(500000, hiworld_car_mapping_get_baud_rate(HIWORLD_CAR_MODEL_PEUGEOT_308S_408_14));

    TEST_ASSERT_FALSE(hiworld_car_mapping_get_profile(0xFF, &profile));

    uint8_t model_id;
    TEST_ASSERT_TRUE(hiworld_car_mapping_get_model_id(VEHICLE_PROFILE_PSA_2004, &model_id));
}

void test_canbox_embedded_firmware_version(void) {
    const char *ver = canbox_get_version();
    TEST_ASSERT_NOT_NULL(ver);
    TEST_ASSERT_TRUE(strlen(ver) >= 14);
    TEST_ASSERT_EQUAL_STRING_LEN("CANBOX-CORE-V", ver, 13);

    /* Test that hiworld_connection context accepts and preserves the full string without truncation */
    hiworld_connection_ctx_t ctx;
    s_mock_uart_tx_len = 0;
    hiworld_conn_init(&ctx, ver, mock_uart_tx, mock_can_config);

    TEST_ASSERT_EQUAL_STRING(ver, ctx.fw_version);

    /* Test transmission of 0xF0 frame with full version string */
    hiworld_conn_send_version(&ctx);
    TEST_ASSERT_TRUE(s_mock_uart_tx_len > 5);
    TEST_ASSERT_EQUAL_HEX8(HIWORLD_SOF1, s_mock_uart_tx_buf[0]);
    TEST_ASSERT_EQUAL_HEX8(HIWORLD_SOF2, s_mock_uart_tx_buf[1]);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)strlen(ver), s_mock_uart_tx_buf[2]);
    TEST_ASSERT_EQUAL_HEX8(HIWORLD_CMD_VERSION_REPORT, s_mock_uart_tx_buf[3]);
    TEST_ASSERT_EQUAL_MEMORY(ver, &s_mock_uart_tx_buf[4], strlen(ver));
}

void test_hiworld_parse_downlink_cmd_f1(void) {
    /* 1. Test standard checksum: 5A A5 02 F1 04 00 F6 (CS = (2 + 0xF1 + 4 + 0 - 1) = 0xF6) */
    const uint8_t stream_std[] = { 0x5A, 0xA5, 0x02, 0xF1, 0x04, 0x00, 0xF6 };
    s_rx_call_count = 0;
    for (size_t i = 0; i < sizeof(stream_std); i++) {
        proto_hiworld_feed_byte(stream_std[i]);
    }
    TEST_ASSERT_EQUAL_INT(1, s_rx_call_count);
    TEST_ASSERT_EQUAL_HEX8(0xF1, s_last_packet.cmd);
    TEST_ASSERT_EQUAL_UINT8(2, s_last_packet.payload_len);
    TEST_ASSERT_EQUAL_HEX8(0x04, s_last_packet.payload[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, s_last_packet.payload[1]);

    /* 2. Test ADB test vector with sum+3 checksum: 5AA502F10400FA (Seek Up) */
    const uint8_t stream_fa[] = { 0x5A, 0xA5, 0x02, 0xF1, 0x04, 0x00, 0xFA };
    s_rx_call_count = 0;
    for (size_t i = 0; i < sizeof(stream_fa); i++) {
        proto_hiworld_feed_byte(stream_fa[i]);
    }
    TEST_ASSERT_EQUAL_INT(1, s_rx_call_count);
    TEST_ASSERT_EQUAL_HEX8(0xF1, s_last_packet.cmd);
    TEST_ASSERT_EQUAL_UINT8(2, s_last_packet.payload_len);
    TEST_ASSERT_EQUAL_HEX8(0x04, s_last_packet.payload[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, s_last_packet.payload[1]);

    /* 3. Test ADB test vector with preset 2: 5AA502F10702FF */
    const uint8_t stream_ff[] = { 0x5A, 0xA5, 0x02, 0xF1, 0x07, 0x02, 0xFF };
    s_rx_call_count = 0;
    for (size_t i = 0; i < sizeof(stream_ff); i++) {
        proto_hiworld_feed_byte(stream_ff[i]);
    }
    TEST_ASSERT_EQUAL_INT(1, s_rx_call_count);
    TEST_ASSERT_EQUAL_HEX8(0xF1, s_last_packet.cmd);
    TEST_ASSERT_EQUAL_UINT8(2, s_last_packet.payload_len);
    TEST_ASSERT_EQUAL_HEX8(0x07, s_last_packet.payload[0]);
    TEST_ASSERT_EQUAL_HEX8(0x02, s_last_packet.payload[1]);

    /* 4. Test ADB test vector with poll query: 5AA5010F1E */
    const uint8_t stream_poll[] = { 0x5A, 0xA5, 0x01, 0x0F, 0x1E };
    s_rx_call_count = 0;
    for (size_t i = 0; i < sizeof(stream_poll); i++) {
        proto_hiworld_feed_byte(stream_poll[i]);
    }
    TEST_ASSERT_EQUAL_INT(1, s_rx_call_count);
    TEST_ASSERT_EQUAL_HEX8(0x0F, s_last_packet.cmd);
    TEST_ASSERT_EQUAL_UINT8(0, s_last_packet.payload_len);
}

void test_hiworld_cmd_0x24_two_mode_handling(void) {
    hiworld_connection_ctx_t ctx;
    hiworld_conn_init(&ctx, "HW_PSA_V2.04", mock_uart_tx, mock_can_config);

    const uint8_t cmd_024_407[] = { 0x5A, 0xA5, 0x02, 0x24, 0x22, 0x00, 0x47 };
    const uint8_t expected_ack[] = { 0x5A, 0xA5, 0x01, 0xFF, 0x24, 0x23 };

    /* 1. Initial 0x24 reception (Case A: Boot):
     * Emits ACK + full static discovery burst (0xF0, 0x71, 0x72, 0xC1). */
    s_mock_uart_tx_len = 0;
    for (size_t i = 0; i < sizeof(cmd_024_407); i++) {
        hiworld_conn_process_rx_byte(&ctx, cmd_024_407[i]);
    }
    TEST_ASSERT_EQUAL_INT(HIWORLD_LINK_ACTIVE, ctx.state);
    TEST_ASSERT_TRUE(ctx.first_024_received);
    TEST_ASSERT_EQUAL_UINT8(0, hiworld_conn_get_024_rr_step(&ctx));
    TEST_ASSERT_TRUE(s_mock_uart_tx_len >= sizeof(expected_ack));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_ack, s_mock_uart_tx_buf, sizeof(expected_ack));

    /* Verify 0xF0 version is in UART output */
    bool found_version = false;
    for (size_t i = 0; i + 3 < s_mock_uart_tx_len; i++) {
        if (s_mock_uart_tx_buf[i] == 0x5A && s_mock_uart_tx_buf[i+1] == 0xA5 && s_mock_uart_tx_buf[i+3] == HIWORLD_CMD_VERSION_REPORT) {
            found_version = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(found_version);

    /* 2. Steady-State Ping 1 (Case B, Step 0 @ t+3s):
     * Emits ACK + static discovery frames (0xF0, 0x71, 0x72, 0xC1). */
    s_mock_uart_tx_len = 0;
    for (size_t i = 0; i < sizeof(cmd_024_407); i++) {
        hiworld_conn_process_rx_byte(&ctx, cmd_024_407[i]);
    }
    TEST_ASSERT_EQUAL_UINT8(1, hiworld_conn_get_024_rr_step(&ctx));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_ack, s_mock_uart_tx_buf, sizeof(expected_ack));

    found_version = false;
    for (size_t i = 0; i + 3 < s_mock_uart_tx_len; i++) {
        if (s_mock_uart_tx_buf[i] == 0x5A && s_mock_uart_tx_buf[i+1] == 0xA5 && s_mock_uart_tx_buf[i+3] == HIWORLD_CMD_VERSION_REPORT) {
            found_version = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(found_version);

    /* 3. Steady-State Ping 2 (Case B, Step 1 @ t+6s):
     * On hiworld_connection UART TX, emits ONLY ACK frame (Central settings pushed via can_router). */
    s_mock_uart_tx_len = 0;
    for (size_t i = 0; i < sizeof(cmd_024_407); i++) {
        hiworld_conn_process_rx_byte(&ctx, cmd_024_407[i]);
    }
    TEST_ASSERT_EQUAL_UINT8(2, hiworld_conn_get_024_rr_step(&ctx));
    TEST_ASSERT_EQUAL_UINT32(sizeof(expected_ack), s_mock_uart_tx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_ack, s_mock_uart_tx_buf, sizeof(expected_ack));

    /* 4. Steady-State Ping 3 (Case B, Step 2 @ t+9s):
     * Emits ONLY ACK frame on ctx->uart_tx. */
    s_mock_uart_tx_len = 0;
    for (size_t i = 0; i < sizeof(cmd_024_407); i++) {
        hiworld_conn_process_rx_byte(&ctx, cmd_024_407[i]);
    }
    TEST_ASSERT_EQUAL_UINT8(3, hiworld_conn_get_024_rr_step(&ctx));
    TEST_ASSERT_EQUAL_UINT32(sizeof(expected_ack), s_mock_uart_tx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_ack, s_mock_uart_tx_buf, sizeof(expected_ack));

    /* 5. Steady-State Ping 4 (Case B, Step 3 @ t+12s):
     * Emits ONLY ACK frame on ctx->uart_tx. Wraps rr_step back to 0. */
    s_mock_uart_tx_len = 0;
    for (size_t i = 0; i < sizeof(cmd_024_407); i++) {
        hiworld_conn_process_rx_byte(&ctx, cmd_024_407[i]);
    }
    TEST_ASSERT_EQUAL_UINT8(0, hiworld_conn_get_024_rr_step(&ctx));
    TEST_ASSERT_EQUAL_UINT32(sizeof(expected_ack), s_mock_uart_tx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_ack, s_mock_uart_tx_buf, sizeof(expected_ack));

    /* 6. Simulated HU Reboot Gap (> 4500 ms):
     * Simulate gap > 4500 ms. Must trigger Case A again. */
    ctx.last_024_rx_ms = hal_get_tick_ms() - 5000;
    s_mock_uart_tx_len = 0;
    for (size_t i = 0; i < sizeof(cmd_024_407); i++) {
        hiworld_conn_process_rx_byte(&ctx, cmd_024_407[i]);
    }
    TEST_ASSERT_EQUAL_UINT8(0, hiworld_conn_get_024_rr_step(&ctx));
    found_version = false;
    for (size_t i = 0; i + 3 < s_mock_uart_tx_len; i++) {
        if (s_mock_uart_tx_buf[i] == 0x5A && s_mock_uart_tx_buf[i+1] == 0xA5 && s_mock_uart_tx_buf[i+3] == HIWORLD_CMD_VERSION_REPORT) {
            found_version = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(found_version);

    /* 7. Model Change (Switch to Model 6 / Peugeot 307):
     * 5A A5 02 24 06 00 2B (CS = (2 + 0x24 + 6 + 0 - 1) = 0x2B) */
    const uint8_t cmd_024_307[] = { 0x5A, 0xA5, 0x02, 0x24, 0x06, 0x00, 0x2B };
    s_mock_uart_tx_len = 0;
    for (size_t i = 0; i < sizeof(cmd_024_307); i++) {
        hiworld_conn_process_rx_byte(&ctx, cmd_024_307[i]);
    }
    TEST_ASSERT_EQUAL_HEX8(0x06, ctx.car_model_id);
    TEST_ASSERT_EQUAL_HEX8(6, s_mock_last_model_id);
    TEST_ASSERT_EQUAL_UINT8(0, hiworld_conn_get_024_rr_step(&ctx));
    found_version = false;
    for (size_t i = 0; i + 3 < s_mock_uart_tx_len; i++) {
        if (s_mock_uart_tx_buf[i] == 0x5A && s_mock_uart_tx_buf[i+1] == 0xA5 && s_mock_uart_tx_buf[i+3] == HIWORLD_CMD_VERSION_REPORT) {
            found_version = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(found_version);
}

void test_hiworld_query_cmd_0x6a_parsing(void) {
    setUp_hiworld();
    /* Query All: 5A A5 01 6A 00 6A */
    const uint8_t q_all[] = { 0x5A, 0xA5, 0x01, 0x6A, 0x00, 0x6A };
    for (size_t i = 0; i < sizeof(q_all); i++) {
        proto_hiworld_feed_byte(q_all[i]);
    }
    TEST_ASSERT_EQUAL_INT(1, s_rx_call_count);
    TEST_ASSERT_EQUAL_HEX8(0x6A, s_last_packet.cmd);
    TEST_ASSERT_EQUAL_UINT8(1, s_last_packet.payload_len);
    TEST_ASSERT_EQUAL_HEX8(0x00, s_last_packet.payload[0]);

    /* Query Doors (0x12): 5A A5 01 6A 12 7C */
    const uint8_t q_doors[] = { 0x5A, 0xA5, 0x01, 0x6A, 0x12, 0x7C };
    for (size_t i = 0; i < sizeof(q_doors); i++) {
        proto_hiworld_feed_byte(q_doors[i]);
    }
    TEST_ASSERT_EQUAL_INT(2, s_rx_call_count);
    TEST_ASSERT_EQUAL_HEX8(0x6A, s_last_packet.cmd);
    TEST_ASSERT_EQUAL_UINT8(1, s_last_packet.payload_len);
    TEST_ASSERT_EQUAL_HEX8(0x12, s_last_packet.payload[0]);
}

void test_hiworld_downlink_gate_unlock_cmd_0x7d_25_01_parsing(void) {
    setUp_hiworld();
    /* 5A A5 02 7D 25 01 A4: CS = (2 + 0x7D + 0x25 + 0x01 - 1) & 0xFF = 0xA4 */
    const uint8_t unlock[] = { 0x5A, 0xA5, 0x02, 0x7D, 0x25, 0x01, 0xA4 };
    for (size_t i = 0; i < sizeof(unlock); i++) {
        proto_hiworld_feed_byte(unlock[i]);
    }
    TEST_ASSERT_EQUAL_INT(1, s_rx_call_count);
    TEST_ASSERT_EQUAL_HEX8(0x7D, s_last_packet.cmd);
    TEST_ASSERT_EQUAL_UINT8(2, s_last_packet.payload_len);
    TEST_ASSERT_EQUAL_HEX8(0x25, s_last_packet.payload[0]);
    TEST_ASSERT_EQUAL_HEX8(0x01, s_last_packet.payload[1]);
}

void test_hiworld_serialize_rejects_zero_len_0x31_and_null_payload(void) {
    uint8_t out[32];
    uint8_t dummy[12] = { 0x4D, 0x08, 0x00, 0x03, 0x00, 0x00, 0x2A, 0x2A, 0x00, 0x00, 0x00, 0x68 };

    /* 0-length and wrong-length 0x31 (Climate) frames must be rejected */
    TEST_ASSERT_EQUAL_UINT(0, proto_hiworld_serialize(HIWORLD_CMD_AIR_CON, NULL, 0, out, sizeof(out)));
    TEST_ASSERT_EQUAL_UINT(0, proto_hiworld_serialize(HIWORLD_CMD_AIR_CON, dummy, 0, out, sizeof(out)));
    TEST_ASSERT_EQUAL_UINT(0, proto_hiworld_serialize(HIWORLD_CMD_AIR_CON, dummy, 5, out, sizeof(out)));
    TEST_ASSERT_EQUAL_UINT(0, proto_hiworld_serialize(HIWORLD_CMD_AIR_CON, NULL, 12, out, sizeof(out)));

    /* Non-zero length with NULL payload must be rejected for any command */
    TEST_ASSERT_EQUAL_UINT(0, proto_hiworld_serialize(0x12, NULL, 10, out, sizeof(out)));

    /* Valid 12-byte 0x31 frame must succeed with exact 17-byte wire framing */
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_AIR_CON, dummy, sizeof(dummy), out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT(17, len);
    TEST_ASSERT_EQUAL_HEX8(0x5A, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0xA5, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x0C, out[2]);
    TEST_ASSERT_EQUAL_HEX8(0x31, out[3]);
    TEST_ASSERT_EQUAL_HEX8(0x50, out[16]);
}
