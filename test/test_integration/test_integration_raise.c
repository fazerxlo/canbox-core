#include "core/canbox_config.h"
typedef int canbox_unused_tu_t;

#if CANBOX_HAS_PROTO_RAISE

#include "test_integration_common.h"
#include "protocols/proto_raise.h"
#include "protocols/raise_car_mapping.h"
#include "core/vehicle_profile.h"

void test_integration_raise_steering_wheel_volume_up_pipeline(void) {
    hu_protocol_set_active(HU_PROTOCOL_RAISE);

    can_frame_t frame = {
        .id = 0x21F,
        .dlc = 2,
        .data = { 0x08, 0x00 } // Vol Up press (0x21F Byte 0 Bit 3)
    };

    can_router_process_can(&frame);

    uint8_t rx_buf[32];
    size_t rx_len = read_uart_output(rx_buf, sizeof(rx_buf));

    // Expected Raise frame: Sync(0x2E), Cmd(0x01), Len(0x02), Payload(0x01, 0x00), Checksum(0xFB)
    const uint8_t expected[] = { 0x2E, 0x01, 0x02, 0x01, 0x00, 0xFB };

    TEST_ASSERT_EQUAL_UINT32(sizeof(expected), rx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, rx_buf, sizeof(expected));

    // Now release the button
    frame.data[0] = 0x00;
    frame.data[1] = 0x00;
    can_router_process_can(&frame);

    rx_len = read_uart_output(rx_buf, sizeof(rx_buf));

    // Expected Raise release frame: Sync(0x2E), Cmd(0x01), Len(0x02), Payload(0x00, 0x00), Checksum(0xFC)
    const uint8_t expected_release[] = { 0x2E, 0x01, 0x02, 0x00, 0x00, 0xFC };

    TEST_ASSERT_EQUAL_UINT32(sizeof(expected_release), rx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_release, rx_buf, sizeof(expected_release));
}

void test_integration_raise_door_status_pipeline(void) {
    hu_protocol_set_active(HU_PROTOCOL_RAISE);

    can_frame_t frame = {
        .id = 0x220,
        .dlc = 2,
        .data = { 0x88, 0x00 } // Driver door (bit 7: 0x80) + Trunk (bit 3: 0x08)
    };

    can_router_process_can(&frame);

    uint8_t rx_buf[32];
    size_t rx_len = read_uart_output(rx_buf, sizeof(rx_buf));

    // In Raise protocol Cmd 0x24:
    // Driver door is bit 0 (0x01), Trunk is bit 6 (0x40) -> Payload = 0x41
    const uint8_t expected[] = { 0x2E, 0x24, 0x01, 0x41, 0x99 };

    TEST_ASSERT_EQUAL_UINT32(sizeof(expected), rx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, rx_buf, sizeof(expected));

    // Verify 1 Hz periodic repetition:
    // Ticks 1 to 9 (100ms - 900ms) must NOT emit door frame (only 5-byte heartbeat ping 0x20)
    for (int tick = 1; tick <= 9; tick++) {
        can_router_periodic_100ms();
        rx_len = read_uart_output(rx_buf, sizeof(rx_buf));
        TEST_ASSERT_EQUAL_UINT32(5, rx_len);
        TEST_ASSERT_EQUAL_HEX8(0x20, rx_buf[1]); // Heartbeat ping only
    }

    // Tick 10 (1000ms / 1s) MUST repeat the door status frame (Cmd 0x24) + Heartbeat (Cmd 0x20)
    can_router_periodic_100ms();
    rx_len = read_uart_output(rx_buf, sizeof(rx_buf));
    TEST_ASSERT_EQUAL_UINT32(sizeof(expected) + 5, rx_len);
    TEST_ASSERT_EQUAL_HEX8(0x24, rx_buf[1]); // Door frame
    TEST_ASSERT_EQUAL_HEX8(0x20, rx_buf[sizeof(expected) + 1]); // Heartbeat frame

    // Now close all doors -> immediate closed frame emitted
    frame.data[0] = 0x00;
    frame.data[1] = 0x00;
    can_router_process_can(&frame);
    rx_len = read_uart_output(rx_buf, sizeof(rx_buf));
    TEST_ASSERT_EQUAL_UINT32(5, rx_len);
    TEST_ASSERT_EQUAL_HEX8(0x24, rx_buf[1]);
    TEST_ASSERT_EQUAL_HEX8(0x00, rx_buf[3]); // All doors closed

    // Subsequent ticks with all doors closed must NOT emit door frames (only heartbeat)
    for (int tick = 1; tick <= 15; tick++) {
        can_router_periodic_100ms();
        rx_len = read_uart_output(rx_buf, sizeof(rx_buf));
        TEST_ASSERT_EQUAL_UINT32(5, rx_len);
        TEST_ASSERT_EQUAL_HEX8(0x20, rx_buf[1]); // Heartbeat only
    }
}

void test_integration_raise_telemetry_periodic_pipeline(void) {
    hu_protocol_set_active(HU_PROTOCOL_RAISE);

    // Engine RPM & Speed CAN frame: RPM=1000 (8000 = 0x1F40), Speed=50 km/h (5000 = 0x1388)
    can_frame_t b6_frame = {
        .id = 0x0B6,
        .dlc = 8,
        .data = { 0x1F, 0x40, 0x13, 0x88, 0x00, 0x00, 0x00, 0x00 }
    };
    can_router_process_can(&b6_frame);

    // Trigger periodic 100ms update
    can_router_periodic_100ms();

    uint8_t rx_buf[64];
    size_t rx_len = read_uart_output(rx_buf, sizeof(rx_buf));

    // Telemetry: Cmd 0x29, Len 0x06, Payload: speed_be16(0x00, 0x32), rpm_be16(0x03, 0xE8), angle_be16(0x00, 0x00)
    // Heartbeat: Cmd 0x20, Len 0x01, Payload: 0x01
    const uint8_t expected_telemetry[] = {
        0x2E, 0x29, 0x06, 0x00, 0x32, 0x03, 0xE8, 0x00, 0x00, 0xB3,
        0x2E, 0x20, 0x01, 0x01, 0xDD
    };

    TEST_ASSERT_EQUAL_UINT32(sizeof(expected_telemetry), rx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_telemetry, rx_buf, sizeof(expected_telemetry));
}

void test_integration_raise_hu_uart_to_canbox_version_query(void) {
    hu_protocol_set_active(HU_PROTOCOL_RAISE);

    // Android Head Unit sends version query packet:
    const uint8_t req[] = { 0x2E, 0x7F, 0x00, 0x80 };

    for (size_t i = 0; i < sizeof(req); i++) {
        can_router_process_uart_byte(req[i]);
    }

    uint8_t rx_buf[32];
    size_t rx_len = read_uart_output(rx_buf, sizeof(rx_buf));

    // Firmware responds with "SW001":
    const uint8_t expected_resp[] = {
        0x2E, 0x7F, 0x05, 'S', 'W', '0', '0', '1', 0x40
    };

    TEST_ASSERT_EQUAL_UINT32(sizeof(expected_resp), rx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_resp, rx_buf, sizeof(expected_resp));
}

void test_integration_raise_runtime_car_selection(void) {
    hu_protocol_set_active(HU_PROTOCOL_RAISE);

    // 1. Initially active profile is PSA
    TEST_ASSERT_EQUAL_INT(VEHICLE_PROFILE_PSA_2004, vehicle_profile_get_active()->id);

    // 2. Android Head Unit sends Car Selection frame for VAG PQ35 (Brand: 0x02, Model: 0x01):
    const uint8_t select_vag[] = { 0x2E, 0xCA, 0x02, 0x02, 0x01, 0x30 };
    for (size_t i = 0; i < sizeof(select_vag); i++) {
        can_router_process_uart_byte(select_vag[i]);
    }

    uint8_t rx_buf[32];
    size_t rx_len = read_uart_output(rx_buf, sizeof(rx_buf));

    const uint8_t expected_ack[] = { 0x2E, 0xCA, 0x03, 0x02, 0x01, 0x01, 0x2E };
    TEST_ASSERT_EQUAL_UINT32(sizeof(expected_ack), rx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_ack, rx_buf, sizeof(expected_ack));

    // Verify active profile switched to VAG
    TEST_ASSERT_EQUAL_INT(VEHICLE_PROFILE_VAG_PQ35, vehicle_profile_get_active()->id);

    // 3. Inject VAG CAN frame on CAN ID 0x5C0 (Vol Up = 0x06)
    can_frame_t vag_can = {
        .id = 0x5C0,
        .dlc = 1,
        .data = { 0x06 }
    };
    can_router_process_can(&vag_can);

    rx_len = read_uart_output(rx_buf, sizeof(rx_buf));
    const uint8_t expected_key[] = { 0x2E, 0x01, 0x02, 0x01, 0x00, 0xFB };
    TEST_ASSERT_EQUAL_UINT32(sizeof(expected_key), rx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_key, rx_buf, sizeof(expected_key));

    // 4. Switch back to PSA (Brand: 0x01, Model: 0x01)
    const uint8_t select_psa[] = { 0x2E, 0xCA, 0x02, 0x01, 0x01, 0x31 };
    for (size_t i = 0; i < sizeof(select_psa); i++) {
        can_router_process_uart_byte(select_psa[i]);
    }

    rx_len = read_uart_output(rx_buf, sizeof(rx_buf));
    TEST_ASSERT_EQUAL_INT(VEHICLE_PROFILE_PSA_2004, vehicle_profile_get_active()->id);
}

void test_integration_raise_downlink_trip_reset_pipeline(void) {
    hu_protocol_set_active(HU_PROTOCOL_RAISE);
    vehicle_profile_set_active(VEHICLE_PROFILE_PSA_2004);

    hal_can_native_clear_sent_frame();
    can_frame_t sent_frame;

    // 1. Android sends Trip 1 Reset: 2E 82 02 41 00 3A
    const uint8_t reset_trip1_cmd[] = { 0x2E, 0x82, 0x02, 0x41, 0x00, 0x3A };
    for (size_t i = 0; i < sizeof(reset_trip1_cmd); i++) {
        can_router_process_uart_byte(reset_trip1_cmd[i]);
    }

    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent_frame));
    TEST_ASSERT_EQUAL_HEX32(0x167, sent_frame.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent_frame.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x8A, sent_frame.data[0]); // 0x80 | 0x0A: Trip 1 Reset
    TEST_ASSERT_EQUAL_HEX8(0x06, sent_frame.data[1]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, sent_frame.data[2]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, sent_frame.data[3]);

    // 2. Android sends Trip 2 Reset: 2E 82 02 22 00 59
    hal_can_native_clear_sent_frame();
    const uint8_t reset_trip2_cmd[] = { 0x2E, 0x82, 0x02, 0x22, 0x00, 0x59 };
    for (size_t i = 0; i < sizeof(reset_trip2_cmd); i++) {
        can_router_process_uart_byte(reset_trip2_cmd[i]);
    }

    TEST_ASSERT_TRUE(hal_can_native_get_last_sent_frame(&sent_frame));
    TEST_ASSERT_EQUAL_HEX32(0x167, sent_frame.id);
    TEST_ASSERT_EQUAL_UINT8(8, sent_frame.dlc);
    TEST_ASSERT_EQUAL_HEX8(0x4C, sent_frame.data[0]); // 0x40 | 0x0C: Trip 2 Reset
    TEST_ASSERT_EQUAL_HEX8(0x06, sent_frame.data[1]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, sent_frame.data[2]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, sent_frame.data[3]);
}


#endif /* CANBOX_HAS_PROTO_RAISE */
