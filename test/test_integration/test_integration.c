#include "unity.h"
#include "core/canbox_config.h"
#include "test_integration_common.h"
#include "hal/hal_uart.h"
#include <fcntl.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>

#define PTY_SYMLINK "/tmp/ttyCanbox"

static int s_slave_fd = -1;

void setUp(void) {
    hal_can_set_silent(false);
    hal_uart_init(UART_BAUD_38400);
    can_router_init();
#if CANBOX_HAS_PROTO_RAISE
    // Default to Raise protocol for base tests
    hu_protocol_set_active(HU_PROTOCOL_RAISE);
#elif CANBOX_HAS_PROTO_HIWORLD
    hu_protocol_set_active(HU_PROTOCOL_HIWORLD);
#endif

    if (s_slave_fd >= 0) {
        close(s_slave_fd);
        s_slave_fd = -1;
    }

    s_slave_fd = open(PTY_SYMLINK, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (s_slave_fd >= 0) {
        uint8_t drain[256];
        while (read(s_slave_fd, drain, sizeof(drain)) > 0) {}
    }
}

void tearDown(void) {
    if (s_slave_fd >= 0) {
        close(s_slave_fd);
        s_slave_fd = -1;
    }
}

size_t read_uart_output(uint8_t *buf, size_t max_len) {
    if (s_slave_fd < 0) {
        return 0;
    }
    // Give a tiny moment for PTY buffers if needed
    usleep(5000);
    ssize_t n = read(s_slave_fd, buf, max_len);
    return (n > 0) ? (size_t)n : 0;
}

// 1. Raise Protocol Integration Tests (test_integration_raise.c)
void test_integration_raise_steering_wheel_volume_up_pipeline(void);
void test_integration_raise_door_status_pipeline(void);
void test_integration_raise_telemetry_periodic_pipeline(void);
void test_integration_raise_hu_uart_to_canbox_version_query(void);
void test_integration_raise_runtime_car_selection(void);
void test_integration_raise_downlink_trip_reset_pipeline(void);

// 2. Hiworld Protocol Integration Tests (test_integration_hiworld.c)
void test_integration_hiworld_steering_wheel_volume_up_pipeline(void);
void test_integration_hiworld_steering_angle_trajectory_pipeline(void);
void test_integration_hiworld_door_status_pipeline(void);
void test_integration_hiworld_telemetry_periodic_pipeline(void);
void test_integration_hiworld_runtime_car_selection_and_handshake(void);
void test_integration_hiworld_tpms_pipeline(void);
void test_integration_hiworld_trip_pipeline(void);
void test_integration_hiworld_downlink_trip_reset_pipeline(void);
void test_integration_hiworld_radar_pipeline(void);
void test_integration_hiworld_reverse_pipeline(void);
void test_integration_hiworld_outside_temp_pipeline(void);
void test_integration_hiworld_reverse_quiescent_no_blinking_or_trajectory(void);
void test_integration_hiworld_native_stalk_0x21f_pipeline(void);
void test_integration_hiworld_stalk_tip_0x221_trip_pipeline(void);
void test_integration_hiworld_console_0x3e5_full_pipeline(void);
void test_integration_hiworld_console_0x3e5_ok_pipeline(void);
void test_integration_hiworld_rd4_volume_and_audio_pipeline(void);
void test_integration_hiworld_rd4_radio_tuner_pipeline(void);
void test_integration_hiworld_rd4_radiotext_pipeline(void);
void test_integration_hiworld_rd4_cd_changer_pipeline(void);
void test_integration_hiworld_rd4_cd_in_dash_pipeline(void);
void test_integration_hiworld_rd4_downlink_resume_queries(void);
void test_integration_hiworld_rd4_preset_list_pipeline(void);
void test_integration_hiworld_rd4_aux_mode_pipeline(void);
void test_integration_hiworld_rd4_radio_off_suppresses_cd_tuner_frames(void);
void test_integration_hiworld_rd4_audio_routing_spec(void);
void test_integration_hiworld_source_switch_suppression(void);
void test_integration_hiworld_multi_hop_source_switch(void);
void test_integration_hiworld_cmd_0xad_03_03_and_02_01_switch_to_line_in_1(void);
void test_integration_hiworld_cmd_0x24_full_state_push(void);
void test_integration_hiworld_0x31_always_12_bytes_after_0x98_cd_text_burst(void);
void test_integration_hiworld_cmd_0x6a_query_handler(void);
void test_integration_hiworld_injection_gate(void);
void test_integration_hiworld_downlink_trip_reset_20_frame_burst(void);
void test_integration_hiworld_peak_telemetry_1hz_rate_limit_and_ign_reset(void);
void test_integration_hiworld_dpf_regen_toast_journal_and_completion(void);

// 3. Bagoo Protocol Integration Tests (test_integration_bagoo.c)
void test_integration_bagoo_steering_wheel_volume_up_pipeline(void);
void test_integration_bagoo_door_status_pipeline(void);
void test_integration_bagoo_hu_uart_to_canbox_version_query(void);

// 4. Real CAN Log Scenario Tests (test_scenario_*.c)
void test_scenario_ignition_off_after_power_on(void);
void test_scenario_ignition_silence_watchdog_forces_sleep_from_on(void);
void test_scenario_ignition_economy_mode_forces_radio_off(void);
void test_scenario_sleeping_bus_blocks_can_tx_on_uart_activity(void);
void test_scenario_lights_off_side_light_on_headlights_on(void);
void test_scenario_lights_drl_daylight_does_not_assert_ill(void);
void test_scenario_handbrake_0x128_authority(void);
void test_scenario_fuel_low_warning_0x128_authority(void);
void test_scenario_acc_power_lifecycle(void);
void test_scenario_zero_can_tx_when_ignition_and_radio_off(void);
void test_scenario_rd4_cold_hotplug_vs_parked_power_knob(void);

int main(void) {
    UNITY_BEGIN();

#if CANBOX_HAS_PROTO_RAISE
    // 1. Raise Protocol Integration Tests
    RUN_TEST(test_integration_raise_steering_wheel_volume_up_pipeline);
    RUN_TEST(test_integration_raise_door_status_pipeline);
    RUN_TEST(test_integration_raise_telemetry_periodic_pipeline);
    RUN_TEST(test_integration_raise_hu_uart_to_canbox_version_query);
    RUN_TEST(test_integration_raise_runtime_car_selection);
    RUN_TEST(test_integration_raise_downlink_trip_reset_pipeline);
#endif

#if CANBOX_HAS_PROTO_HIWORLD
    // 2. Hiworld Protocol Integration Tests
    RUN_TEST(test_integration_hiworld_steering_wheel_volume_up_pipeline);
    RUN_TEST(test_integration_hiworld_steering_angle_trajectory_pipeline);
    RUN_TEST(test_integration_hiworld_door_status_pipeline);
    RUN_TEST(test_integration_hiworld_telemetry_periodic_pipeline);
    RUN_TEST(test_integration_hiworld_runtime_car_selection_and_handshake);
    RUN_TEST(test_integration_hiworld_tpms_pipeline);
    RUN_TEST(test_integration_hiworld_trip_pipeline);
    RUN_TEST(test_integration_hiworld_downlink_trip_reset_pipeline);
    RUN_TEST(test_integration_hiworld_radar_pipeline);
    RUN_TEST(test_integration_hiworld_reverse_pipeline);
    RUN_TEST(test_integration_hiworld_outside_temp_pipeline);
    RUN_TEST(test_integration_hiworld_reverse_quiescent_no_blinking_or_trajectory);
    RUN_TEST(test_integration_hiworld_native_stalk_0x21f_pipeline);
    RUN_TEST(test_integration_hiworld_stalk_tip_0x221_trip_pipeline);
    RUN_TEST(test_integration_hiworld_console_0x3e5_full_pipeline);
    RUN_TEST(test_integration_hiworld_console_0x3e5_ok_pipeline);
    RUN_TEST(test_integration_hiworld_rd4_volume_and_audio_pipeline);
    RUN_TEST(test_integration_hiworld_rd4_radio_tuner_pipeline);
    RUN_TEST(test_integration_hiworld_rd4_radiotext_pipeline);
    RUN_TEST(test_integration_hiworld_rd4_cd_changer_pipeline);
    RUN_TEST(test_integration_hiworld_rd4_cd_in_dash_pipeline);
    RUN_TEST(test_integration_hiworld_rd4_downlink_resume_queries);
    RUN_TEST(test_integration_hiworld_rd4_preset_list_pipeline);
    RUN_TEST(test_integration_hiworld_rd4_aux_mode_pipeline);
    RUN_TEST(test_integration_hiworld_rd4_radio_off_suppresses_cd_tuner_frames);
    RUN_TEST(test_integration_hiworld_rd4_audio_routing_spec);
    RUN_TEST(test_integration_hiworld_source_switch_suppression);
    RUN_TEST(test_integration_hiworld_multi_hop_source_switch);
    RUN_TEST(test_integration_hiworld_cmd_0xad_03_03_and_02_01_switch_to_line_in_1);
    RUN_TEST(test_integration_hiworld_cmd_0x24_full_state_push);
    RUN_TEST(test_integration_hiworld_0x31_always_12_bytes_after_0x98_cd_text_burst);
    RUN_TEST(test_integration_hiworld_cmd_0x6a_query_handler);
    RUN_TEST(test_integration_hiworld_injection_gate);
    RUN_TEST(test_integration_hiworld_downlink_trip_reset_20_frame_burst);
    RUN_TEST(test_integration_hiworld_peak_telemetry_1hz_rate_limit_and_ign_reset);
    RUN_TEST(test_integration_hiworld_dpf_regen_toast_journal_and_completion);
#endif

#if CANBOX_HAS_PROTO_BAGOO
    // 3. Bagoo Protocol Integration Tests
    RUN_TEST(test_integration_bagoo_steering_wheel_volume_up_pipeline);
    RUN_TEST(test_integration_bagoo_door_status_pipeline);
    RUN_TEST(test_integration_bagoo_hu_uart_to_canbox_version_query);
#endif

    // 4. Real CAN Log Scenarios
    RUN_TEST(test_scenario_ignition_off_after_power_on);
    RUN_TEST(test_scenario_ignition_silence_watchdog_forces_sleep_from_on);
    RUN_TEST(test_scenario_ignition_economy_mode_forces_radio_off);
    RUN_TEST(test_scenario_sleeping_bus_blocks_can_tx_on_uart_activity);
    RUN_TEST(test_scenario_lights_off_side_light_on_headlights_on);
    RUN_TEST(test_scenario_lights_drl_daylight_does_not_assert_ill);
    RUN_TEST(test_scenario_handbrake_0x128_authority);
    RUN_TEST(test_scenario_fuel_low_warning_0x128_authority);
    RUN_TEST(test_scenario_acc_power_lifecycle);
    RUN_TEST(test_scenario_zero_can_tx_when_ignition_and_radio_off);
    RUN_TEST(test_scenario_rd4_cold_hotplug_vs_parked_power_knob);

    return UNITY_END();
}

