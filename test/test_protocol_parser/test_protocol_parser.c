#include "unity.h"
#include "hal/hal_can.h"
#include "core/vehicle_profile.h"
#include "protocols/hu_protocol.h"
#include "protocols/hu_protocol_driver.h"

void setUp_raise(void);
void setUp_hiworld(void);
void setUp_bagoo(void);
void setUp_peugeot_407(void);

void setUp(void) {
    hal_can_set_silent(false);
    setUp_raise();
    setUp_hiworld();
    setUp_bagoo();
    setUp_peugeot_407();
}

void tearDown(void) {
}

// Raise protocol test declarations
void test_raise_serialize_valid_packet(void);
void test_raise_serialize_buffer_too_small(void);
void test_raise_parse_valid_frame(void);
void test_raise_parse_zero_length_payload(void);
void test_raise_reject_corrupted_checksum(void);
void test_raise_ignore_preceding_noise(void);
void test_raise_resync_on_invalid_length(void);
void test_raise_car_mapping_lookup(void);
void test_raise_parse_car_model_select_packet(void);

// Bagoo protocol test declarations
void test_bagoo_serialize_valid_packet(void);
void test_bagoo_serialize_buffer_too_small(void);
void test_bagoo_parse_valid_dump_frames(void);
void test_bagoo_reject_corrupted_checksum(void);
void test_bagoo_ignore_preceding_noise(void);

// Peugeot 407 SPEC_01 test declarations
void test_peugeot_407_stalk_buttons_press_and_release(void);
void test_peugeot_407_stalk_rotary_encoder(void);
void test_peugeot_407_stalk_0x21f_buttons_and_rotary(void);
void test_peugeot_407_stalk_tip_0x221_trip_button(void);
void test_peugeot_407_console_0x3e5_buttons(void);
void test_peugeot_407_console_0x3e5_edge_cases(void);
void test_peugeot_407_verification_vector_1_vol_up(void);
void test_peugeot_407_verification_vector_2_climate(void);
void test_peugeot_407_hvac_defrost_and_recirc(void);
void test_peugeot_407_rear_defrost_detection(void);
void test_peugeot_407_hvac_0x1e3_full_decoding(void);
void test_peugeot_407_verification_vector_3_parking_radar(void);
void test_peugeot_407_front_parking_radar(void);
void test_peugeot_407_radar_hiworld_vector_1_obstacle_rear_center(void);
void test_peugeot_407_radar_hiworld_vector_2_quiescent_all_clear(void);
void test_peugeot_407_radar_aee2010_0x260_and_0x270(void);
void test_peugeot_407_radar_zone_mapping_and_boundaries(void);
void test_peugeot_407_radar_inactive_sentinel_clearing(void);
void test_peugeot_407_trip_computer_0x165_and_0x1a5(void);
void test_peugeot_407_reverse_state(void);
void test_peugeot_407_trip_hiworld_vector_1_instant_fuel(void);
void test_peugeot_407_trip_hiworld_vector_stationary_sentinel(void);
void test_peugeot_407_trip_hiworld_vector_target_mileage_dump(void);
void test_peugeot_407_trip_hiworld_vector_2_trip1_historical(void);
void test_peugeot_407_trip_hiworld_vector_3_trip2_historical(void);
void test_peugeot_407_trip_hiworld_vector_4_fast_dynamics_0x0b6(void);
void test_peugeot_407_trip_hiworld_bsi_slow_data_0x0f6(void);
void test_peugeot_407_trip_hiworld_speed_fallback(void);
void test_peugeot_407_trip_hiworld_boundary_and_null_safety(void);
void test_peugeot_407_trip_reset_frames(void);
void test_peugeot_407_telemetry_1a_vector1(void);
void test_peugeot_407_telemetry_1a_vector2(void);
void test_peugeot_407_eb_oil_level_and_service(void);
void test_peugeot_407_telemetry_1a_can_decoding_and_guards(void);
void test_peugeot_407_verification_vector_4_doors(void);
void test_peugeot_407_doors_all_open_with_handbrake(void);
void test_peugeot_407_doors_0x220_idle_data_04_00(void);
void test_peugeot_407_doors_hiworld_vector_1_driver_front(void);
void test_peugeot_407_doors_hiworld_all_open(void);
void test_peugeot_407_doors_hiworld_discrete_bits(void);
void test_peugeot_407_doors_decode_extended_signals(void);
void test_peugeot_407_psa_doors_ctx_pipeline(void);
void test_peugeot_407_hiworld_doors_boundary_checks(void);
void test_peugeot_407_steering_wheel_angle(void);
void test_peugeot_407_jbl_amplifier(void);
void test_peugeot_407_rd4_volume(void);
void test_peugeot_407_rd4_audio_settings(void);
void test_peugeot_407_rd4_hiworld_frame_build(void);
void test_peugeot_407_cd_changer_and_rds(void);
void test_peugeot_407_rd4_vector_1_fm_tuner(void);
void test_peugeot_407_rd4_vector_2_isotp_radiotext(void);
void test_peugeot_407_rd4_vector_3_cd_changer(void);
void test_peugeot_407_rd4_cd_in_dash_playback(void);
void test_peugeot_407_rd4_cd_tray_mechanism(void);
void test_peugeot_407_rd4_cd_ground_truth_dump(void);
void test_peugeot_407_rd4_source_and_wavebands(void);
void test_peugeot_407_rd4_frequency_and_ta_stability(void);
void test_peugeot_407_rd4_preset_memory_list(void);
void test_peugeot_407_rd4_cd_text_0x0a4_and_cmd_0x98(void);
void test_peugeot_407_rd4_cd_list_0x125_and_cmd_0x99(void);

// Peugeot 407 SPEC_02 test declarations
void test_psa_extended_tpms_numeric(void);
void test_psa_extended_tpms_temp_and_alarms(void);
void test_psa_extended_tpms_discrete_alarms(void);
void test_peugeot_407_tpms_hiworld_vector_1_nominal(void);
void test_peugeot_407_tpms_hiworld_vector_2_asymmetric_low(void);
void test_peugeot_407_tpms_hiworld_vector_3_puncture(void);
void test_peugeot_407_tpms_hiworld_0x3a1_pressures(void);
void test_peugeot_407_tpms_hiworld_0x1e1_status_enum(void);
void test_peugeot_407_tpms_standby_guard(void);
void test_peugeot_407_tpms_two_tier_hybrid(void);
void test_peugeot_407_tpms_hiworld_pipeline_and_boundaries(void);
void test_psa_extended_start_stop(void);
void test_psa_extended_cruise_memory(void);
void test_psa_extended_decode_cruise_0x1a8(void);
void test_psa_extended_adas(void);
void test_psa_extended_decode_alerts_0x168(void);
void test_peugeot_407_hvac_hiworld(void);
void test_peugeot_407_alert_single_abs(void);
void test_peugeot_407_alert_single_suspension(void);
void test_peugeot_407_alert_single_low_fuel(void);
void test_peugeot_407_alert_journal_multi(void);
void test_peugeot_407_alert_journal_clear(void);
void test_peugeot_407_alert_router_pipeline_and_query(void);
void test_peugeot_407_alert_boundary_and_malformed(void);
void test_peugeot_407_alert_journal_block_multiplexed_real_log(void);
void test_peugeot_407_alert_diagnostic_cycle_and_toggle_bit(void);
void test_peugeot_407_csv_alerts_iteration(void);
void test_peugeot_407_custom_alert_severities_lookup(void);
void test_peugeot_407_custom_cockpit_check_sequence(void);
void test_peugeot_407_custom_summary_table_and_empty_clearance(void);
void test_peugeot_407_custom_downlink_0x2f_response(void);
void test_can_id_filter_enforcement(void);
void test_peugeot_407_dpf_manual_defrost_no_alert(void);
void test_peugeot_407_dpf_debounce_trigger_and_journal_merge(void);
void test_peugeot_407_dpf_engine_off_and_ignition_off_reset(void);
void test_peugeot_407_dpf_0xea_d2_encoding_and_completion(void);
void test_peugeot_407_aux_mode_suppression(void);
void test_peugeot_407_rd4_audio_source_switching(void);
void test_peugeot_407_rd4_station_list_trigger(void);
void test_peugeot_407_rd4_source_switch_lockout_and_suppression(void);
void test_peugeot_407_rd4_physical_button_debounce(void);
void test_peugeot_407_rd4_cd_switch_intermediate_aux1_stepping(void);
void test_peugeot_407_rd4_no_premature_pulse_when_new_cmd_arrives(void);
void test_peugeot_407_rd4_confirm_timeout_350ms(void);
void test_peugeot_407_rd4_post_target_settle_guard(void);
void test_peugeot_407_rd4_physical_override_blocks_periodic_0xad_02_01(void);
void test_peugeot_407_rd4_reset_zero_volume_and_0xa1_loop_suppression(void);
void test_peugeot_407_rd4_cmd_0xad_switches_to_line_in_1(void);
void test_peugeot_407_rd4_source_transition_mute(void);
void test_peugeot_407_station_list_scroll_closed_loop_success(void);
void test_peugeot_407_station_list_scroll_timeout_retry_and_abort(void);
void test_peugeot_407_rd4_f1_key_pulses(void);
void test_peugeot_407_rd4_f1_preset_navigation(void);
void test_peugeot_407_def13_dedupe_back_to_back_0x84_on_ad_pair(void);
void test_peugeot_407_downlink_0x21_fascia_3e5_mdf_gating(void);

// Peugeot 407 Car Configuration & Personalization (SPEC_11) declarations
void test_peugeot_407_car_config_vector1_follow_me_home_downlink(void);
void test_peugeot_407_car_config_vector2_drl_downlink(void);
void test_peugeot_407_car_config_vector3_rear_wiper_downlink(void);
void test_peugeot_407_car_config_vector4_bsi_to_uplink_0x76(void);
void test_peugeot_407_car_config_extended_settings_downlink(void);
void test_peugeot_407_car_config_central_state2_builder(void);
void test_peugeot_407_car_config_boundary_and_guards(void);
void test_peugeot_407_car_config_disconnected_mdf_authority(void);
void test_peugeot_407_car_config_bsi_rejection_timeout(void);
void test_peugeot_407_virtual_mdf_periodic_broadcast(void);
void test_peugeot_407_virtual_mdf_suppression_when_ign_off(void);
void test_peugeot_407_mdf_coexistence_suppression(void);
void test_peugeot_407_matrix_cluster_page_cycling(void);
void test_peugeot_407_matrix_cluster_inactivity_timeout(void);
void test_peugeot_407_trip_reset_0x167(void);
void test_peugeot_407_clim_1ed_ac_on_to_off(void);
void test_peugeot_407_clim_1ed_ac_off_to_on(void);
void test_peugeot_407_clim_1ed_dual_to_mono(void);
void test_peugeot_407_clim_1ed_mono_to_dual(void);
void test_peugeot_407_clim_1ed_combined_state_preservation(void);
void test_peugeot_407_clim_1ed_boot_defaults_mono_when_zones_match(void);
void test_peugeot_407_car_config_auto_light_0x7d_0x17_roundtrip(void);
void test_peugeot_407_car_config_adaptive_headlights_0x7b_0x26_roundtrip(void);
void test_peugeot_407_car_config_fmh_0x7b_0x06_all_values_roundtrip(void);
void test_peugeot_407_car_config_ambiance_b3_7_no_fmh_clobber(void);
void test_peugeot_407_car_config_door_boot_b1_roundtrip(void);
void test_peugeot_407_car_config_mdf_and_inhibit_guards(void);
void test_peugeot_407_virtual_mdf_0x0df_audio_menu_ack(void);

// Hiworld protocol test declarations
void test_hiworld_serialize_valid_packet(void);
void test_hiworld_parse_valid_stream(void);
void test_hiworld_reject_bad_checksum(void);
void test_hiworld_resync_after_false_sync1(void);
void test_hiworld_verification_vector_1_car_type_set(void);
void test_hiworld_verification_vector_2_version_report(void);
void test_hiworld_verification_vector_3_feature_enables(void);
void test_hiworld_verification_vector_4_gps_time_sync(void);
void test_hiworld_connection_periodic_ping(void);
void test_hiworld_car_mapping_lookup(void);
void test_canbox_embedded_firmware_version(void);
void test_hiworld_parse_downlink_cmd_f1(void);
void test_hiworld_cmd_0x24_two_mode_handling(void);
void test_hiworld_query_cmd_0x6a_parsing(void);
void test_hiworld_downlink_gate_unlock_cmd_0x7d_25_01_parsing(void);

// Driver manager tests
void test_hu_protocol_driver_switching(void) {
    TEST_ASSERT_TRUE(hu_protocol_set_active(HU_PROTOCOL_RAISE));
    TEST_ASSERT_EQUAL_STRING("Raise", hu_protocol_get_active()->name);

    TEST_ASSERT_TRUE(hu_protocol_set_active(HU_PROTOCOL_HIWORLD));
    TEST_ASSERT_EQUAL_STRING("Hiworld", hu_protocol_get_active()->name);

    TEST_ASSERT_TRUE(hu_protocol_set_active(HU_PROTOCOL_BAGOO));
    TEST_ASSERT_EQUAL_STRING("Bagoo", hu_protocol_get_active()->name);

    // Invalid protocol ID
    TEST_ASSERT_FALSE(hu_protocol_set_active(HU_PROTOCOL_COUNT));

    // Reset back to Raise for default
    TEST_ASSERT_TRUE(hu_protocol_set_active(HU_PROTOCOL_RAISE));
}

extern bool can_router_psa_static_bitmask_contains(uint32_t can_id);
extern const vehicle_profile_t g_profile_psa;

void test_psa_static_filter_bitmask_matches_rules(void) {
    TEST_ASSERT_TRUE(vehicle_profile_set_active(VEHICLE_PROFILE_PSA_2004));
    can_router_rebuild_filter();

    for (uint32_t id = 0; id <= 0x7FFu; id++) {
        bool in_rules = false;
        for (uint8_t i = 0; i < g_profile_psa.rule_count; i++) {
            if (g_profile_psa.rules[i].can_id == id) {
                in_rules = true;
                break;
            }
        }
        TEST_ASSERT_EQUAL(in_rules, can_router_is_id_allowed(id));
        TEST_ASSERT_EQUAL(in_rules, can_router_psa_static_bitmask_contains(id));
    }

    TEST_ASSERT_FALSE(can_router_is_id_allowed(0x800u));
    TEST_ASSERT_FALSE(can_router_psa_static_bitmask_contains(0x800u));
}

int main(void) {
    UNITY_BEGIN();

    // Protocol Driver Switching & Static PSA Filter Bitmask
    RUN_TEST(test_hu_protocol_driver_switching);
    RUN_TEST(test_psa_static_filter_bitmask_matches_rules);

    // Raise Protocol Unit Tests
    RUN_TEST(test_raise_serialize_valid_packet);
    RUN_TEST(test_raise_serialize_buffer_too_small);
    RUN_TEST(test_raise_parse_valid_frame);
    RUN_TEST(test_raise_parse_zero_length_payload);
    RUN_TEST(test_raise_reject_corrupted_checksum);
    RUN_TEST(test_raise_ignore_preceding_noise);
    RUN_TEST(test_raise_resync_on_invalid_length);
    RUN_TEST(test_raise_car_mapping_lookup);
    RUN_TEST(test_raise_parse_car_model_select_packet);

    // Bagoo Protocol Unit Tests
    RUN_TEST(test_bagoo_serialize_valid_packet);
    RUN_TEST(test_bagoo_serialize_buffer_too_small);
    RUN_TEST(test_bagoo_parse_valid_dump_frames);
    RUN_TEST(test_bagoo_reject_corrupted_checksum);
    RUN_TEST(test_bagoo_ignore_preceding_noise);

    // Peugeot 407 SPEC_01 Unit Tests & Verification Vectors
    RUN_TEST(test_peugeot_407_stalk_buttons_press_and_release);
    RUN_TEST(test_peugeot_407_stalk_rotary_encoder);
    RUN_TEST(test_peugeot_407_stalk_0x21f_buttons_and_rotary);
    RUN_TEST(test_peugeot_407_stalk_tip_0x221_trip_button);
    RUN_TEST(test_peugeot_407_console_0x3e5_buttons);
    RUN_TEST(test_peugeot_407_console_0x3e5_edge_cases);
    RUN_TEST(test_peugeot_407_verification_vector_1_vol_up);
    RUN_TEST(test_peugeot_407_verification_vector_2_climate);
    RUN_TEST(test_peugeot_407_hvac_defrost_and_recirc);
    RUN_TEST(test_peugeot_407_rear_defrost_detection);
    RUN_TEST(test_peugeot_407_hvac_0x1e3_full_decoding);
    RUN_TEST(test_peugeot_407_verification_vector_3_parking_radar);
    RUN_TEST(test_peugeot_407_front_parking_radar);
    RUN_TEST(test_peugeot_407_radar_hiworld_vector_1_obstacle_rear_center);
    RUN_TEST(test_peugeot_407_radar_hiworld_vector_2_quiescent_all_clear);
    RUN_TEST(test_peugeot_407_radar_aee2010_0x260_and_0x270);
    RUN_TEST(test_peugeot_407_radar_zone_mapping_and_boundaries);
    RUN_TEST(test_peugeot_407_radar_inactive_sentinel_clearing);
    RUN_TEST(test_peugeot_407_trip_computer_0x165_and_0x1a5);
    RUN_TEST(test_peugeot_407_reverse_state);
    RUN_TEST(test_peugeot_407_trip_hiworld_vector_1_instant_fuel);
    RUN_TEST(test_peugeot_407_trip_hiworld_vector_stationary_sentinel);
    RUN_TEST(test_peugeot_407_trip_hiworld_vector_target_mileage_dump);
    RUN_TEST(test_peugeot_407_trip_hiworld_vector_2_trip1_historical);
    RUN_TEST(test_peugeot_407_trip_hiworld_vector_3_trip2_historical);
    RUN_TEST(test_peugeot_407_trip_hiworld_vector_4_fast_dynamics_0x0b6);
    RUN_TEST(test_peugeot_407_trip_hiworld_bsi_slow_data_0x0f6);
    RUN_TEST(test_peugeot_407_trip_hiworld_speed_fallback);
    RUN_TEST(test_peugeot_407_trip_hiworld_boundary_and_null_safety);
    RUN_TEST(test_peugeot_407_trip_reset_frames);
    RUN_TEST(test_peugeot_407_telemetry_1a_vector1);
    RUN_TEST(test_peugeot_407_telemetry_1a_vector2);
    RUN_TEST(test_peugeot_407_eb_oil_level_and_service);
    RUN_TEST(test_peugeot_407_telemetry_1a_can_decoding_and_guards);
    RUN_TEST(test_peugeot_407_verification_vector_4_doors);
    RUN_TEST(test_peugeot_407_doors_all_open_with_handbrake);
    RUN_TEST(test_peugeot_407_doors_0x220_idle_data_04_00);
    RUN_TEST(test_peugeot_407_doors_hiworld_vector_1_driver_front);
    RUN_TEST(test_peugeot_407_doors_hiworld_all_open);
    RUN_TEST(test_peugeot_407_doors_hiworld_discrete_bits);
    RUN_TEST(test_peugeot_407_doors_decode_extended_signals);
    RUN_TEST(test_peugeot_407_psa_doors_ctx_pipeline);
    RUN_TEST(test_peugeot_407_hiworld_doors_boundary_checks);
    RUN_TEST(test_peugeot_407_steering_wheel_angle);
    RUN_TEST(test_peugeot_407_jbl_amplifier);
    RUN_TEST(test_peugeot_407_rd4_volume);
    RUN_TEST(test_peugeot_407_rd4_audio_settings);
    RUN_TEST(test_peugeot_407_rd4_hiworld_frame_build);
    RUN_TEST(test_peugeot_407_cd_changer_and_rds);
    RUN_TEST(test_peugeot_407_rd4_vector_1_fm_tuner);
    RUN_TEST(test_peugeot_407_rd4_vector_2_isotp_radiotext);
    RUN_TEST(test_peugeot_407_rd4_vector_3_cd_changer);
    RUN_TEST(test_peugeot_407_rd4_cd_in_dash_playback);
    RUN_TEST(test_peugeot_407_rd4_cd_tray_mechanism);
    RUN_TEST(test_peugeot_407_rd4_cd_ground_truth_dump);
    RUN_TEST(test_peugeot_407_rd4_source_and_wavebands);
    RUN_TEST(test_peugeot_407_rd4_frequency_and_ta_stability);
    RUN_TEST(test_peugeot_407_rd4_preset_memory_list);
    RUN_TEST(test_peugeot_407_rd4_cd_text_0x0a4_and_cmd_0x98);
    RUN_TEST(test_peugeot_407_rd4_cd_list_0x125_and_cmd_0x99);

    // Peugeot 407 SPEC_02 Extended Unit Tests & Verification Vectors
    RUN_TEST(test_psa_extended_tpms_numeric);
    RUN_TEST(test_psa_extended_tpms_temp_and_alarms);
    RUN_TEST(test_psa_extended_tpms_discrete_alarms);
    RUN_TEST(test_peugeot_407_tpms_hiworld_vector_1_nominal);
    RUN_TEST(test_peugeot_407_tpms_hiworld_vector_2_asymmetric_low);
    RUN_TEST(test_peugeot_407_tpms_hiworld_vector_3_puncture);
    RUN_TEST(test_peugeot_407_tpms_hiworld_0x3a1_pressures);
    RUN_TEST(test_peugeot_407_tpms_hiworld_0x1e1_status_enum);
    RUN_TEST(test_peugeot_407_tpms_standby_guard);
    RUN_TEST(test_peugeot_407_tpms_two_tier_hybrid);
    RUN_TEST(test_peugeot_407_tpms_hiworld_pipeline_and_boundaries);
    RUN_TEST(test_psa_extended_start_stop);
    RUN_TEST(test_psa_extended_cruise_memory);
    RUN_TEST(test_psa_extended_decode_cruise_0x1a8);
    RUN_TEST(test_psa_extended_adas);
    RUN_TEST(test_psa_extended_decode_alerts_0x168);
    RUN_TEST(test_peugeot_407_hvac_hiworld);
    RUN_TEST(test_peugeot_407_alert_single_abs);
    RUN_TEST(test_peugeot_407_alert_single_suspension);
    RUN_TEST(test_peugeot_407_alert_single_low_fuel);
    RUN_TEST(test_peugeot_407_alert_journal_multi);
    RUN_TEST(test_peugeot_407_alert_journal_clear);
    RUN_TEST(test_peugeot_407_alert_router_pipeline_and_query);
    RUN_TEST(test_peugeot_407_alert_boundary_and_malformed);
    RUN_TEST(test_peugeot_407_alert_journal_block_multiplexed_real_log);
    RUN_TEST(test_peugeot_407_alert_diagnostic_cycle_and_toggle_bit);
    RUN_TEST(test_peugeot_407_csv_alerts_iteration);
    RUN_TEST(test_peugeot_407_custom_alert_severities_lookup);
    RUN_TEST(test_peugeot_407_custom_cockpit_check_sequence);
    RUN_TEST(test_peugeot_407_custom_summary_table_and_empty_clearance);
    RUN_TEST(test_peugeot_407_custom_downlink_0x2f_response);
    RUN_TEST(test_can_id_filter_enforcement);
    RUN_TEST(test_peugeot_407_dpf_manual_defrost_no_alert);
    RUN_TEST(test_peugeot_407_dpf_debounce_trigger_and_journal_merge);
    RUN_TEST(test_peugeot_407_dpf_engine_off_and_ignition_off_reset);
    RUN_TEST(test_peugeot_407_dpf_0xea_d2_encoding_and_completion);
    RUN_TEST(test_peugeot_407_aux_mode_suppression);
    RUN_TEST(test_peugeot_407_rd4_audio_source_switching);
    RUN_TEST(test_peugeot_407_rd4_station_list_trigger);
    RUN_TEST(test_peugeot_407_rd4_source_switch_lockout_and_suppression);
    RUN_TEST(test_peugeot_407_rd4_physical_button_debounce);
    RUN_TEST(test_peugeot_407_rd4_cd_switch_intermediate_aux1_stepping);
    RUN_TEST(test_peugeot_407_rd4_no_premature_pulse_when_new_cmd_arrives);
    RUN_TEST(test_peugeot_407_rd4_confirm_timeout_350ms);
    RUN_TEST(test_peugeot_407_rd4_post_target_settle_guard);
    RUN_TEST(test_peugeot_407_rd4_physical_override_blocks_periodic_0xad_02_01);
    RUN_TEST(test_peugeot_407_rd4_reset_zero_volume_and_0xa1_loop_suppression);
    RUN_TEST(test_peugeot_407_rd4_cmd_0xad_switches_to_line_in_1);
    RUN_TEST(test_peugeot_407_rd4_source_transition_mute);
    RUN_TEST(test_peugeot_407_station_list_scroll_closed_loop_success);
    RUN_TEST(test_peugeot_407_station_list_scroll_timeout_retry_and_abort);
    RUN_TEST(test_peugeot_407_rd4_f1_key_pulses);
    RUN_TEST(test_peugeot_407_rd4_f1_preset_navigation);
    RUN_TEST(test_peugeot_407_def13_dedupe_back_to_back_0x84_on_ad_pair);
    RUN_TEST(test_peugeot_407_downlink_0x21_fascia_3e5_mdf_gating);

    // Peugeot 407 Car Configuration & Personalization (SPEC_11)
    RUN_TEST(test_peugeot_407_car_config_vector1_follow_me_home_downlink);
    RUN_TEST(test_peugeot_407_car_config_vector2_drl_downlink);
    RUN_TEST(test_peugeot_407_car_config_vector3_rear_wiper_downlink);
    RUN_TEST(test_peugeot_407_car_config_vector4_bsi_to_uplink_0x76);
    RUN_TEST(test_peugeot_407_car_config_extended_settings_downlink);
    RUN_TEST(test_peugeot_407_car_config_central_state2_builder);
    RUN_TEST(test_peugeot_407_car_config_boundary_and_guards);
    RUN_TEST(test_peugeot_407_car_config_disconnected_mdf_authority);
    RUN_TEST(test_peugeot_407_car_config_bsi_rejection_timeout);
    RUN_TEST(test_peugeot_407_virtual_mdf_periodic_broadcast);
    RUN_TEST(test_peugeot_407_virtual_mdf_suppression_when_ign_off);
    RUN_TEST(test_peugeot_407_mdf_coexistence_suppression);
    RUN_TEST(test_peugeot_407_matrix_cluster_page_cycling);
    RUN_TEST(test_peugeot_407_matrix_cluster_inactivity_timeout);
    RUN_TEST(test_peugeot_407_trip_reset_0x167);
    RUN_TEST(test_peugeot_407_clim_1ed_ac_on_to_off);
    RUN_TEST(test_peugeot_407_clim_1ed_ac_off_to_on);
    RUN_TEST(test_peugeot_407_clim_1ed_dual_to_mono);
    RUN_TEST(test_peugeot_407_clim_1ed_mono_to_dual);
    RUN_TEST(test_peugeot_407_clim_1ed_combined_state_preservation);
    RUN_TEST(test_peugeot_407_clim_1ed_boot_defaults_mono_when_zones_match);
    RUN_TEST(test_peugeot_407_car_config_auto_light_0x7d_0x17_roundtrip);
    RUN_TEST(test_peugeot_407_car_config_adaptive_headlights_0x7b_0x26_roundtrip);
    RUN_TEST(test_peugeot_407_car_config_fmh_0x7b_0x06_all_values_roundtrip);
    RUN_TEST(test_peugeot_407_car_config_ambiance_b3_7_no_fmh_clobber);
    RUN_TEST(test_peugeot_407_car_config_door_boot_b1_roundtrip);
    RUN_TEST(test_peugeot_407_car_config_mdf_and_inhibit_guards);
    RUN_TEST(test_peugeot_407_virtual_mdf_0x0df_audio_menu_ack);

    // Hiworld Protocol Unit Tests
    RUN_TEST(test_hiworld_serialize_valid_packet);
    RUN_TEST(test_hiworld_parse_valid_stream);
    RUN_TEST(test_hiworld_reject_bad_checksum);
    RUN_TEST(test_hiworld_resync_after_false_sync1);
    RUN_TEST(test_hiworld_verification_vector_1_car_type_set);
    RUN_TEST(test_hiworld_verification_vector_2_version_report);
    RUN_TEST(test_hiworld_verification_vector_3_feature_enables);
    RUN_TEST(test_hiworld_verification_vector_4_gps_time_sync);
    RUN_TEST(test_hiworld_connection_periodic_ping);
    RUN_TEST(test_hiworld_car_mapping_lookup);
    RUN_TEST(test_canbox_embedded_firmware_version);
    RUN_TEST(test_hiworld_parse_downlink_cmd_f1);
    RUN_TEST(test_hiworld_cmd_0x24_two_mode_handling);
    RUN_TEST(test_hiworld_query_cmd_0x6a_parsing);
    RUN_TEST(test_hiworld_downlink_gate_unlock_cmd_0x7d_25_01_parsing);
    extern void test_hiworld_serialize_rejects_zero_len_0x31_and_null_payload(void);
    RUN_TEST(test_hiworld_serialize_rejects_zero_len_0x31_and_null_payload);

    // CAN Sniffer Mode (30-second Reconstructable Delta Sniffer)
    extern void test_can_sniffer_0xd0_start_stop_and_ack(void);
    extern void test_can_sniffer_dedup_and_delta_trigger(void);
    extern void test_can_sniffer_tx_logging_and_filter_bypass(void);
    extern void test_can_sniffer_pacing_and_summary_flush(void);
    extern void test_can_sniffer_suppresses_hu_actions_locks_acc_and_lights(void);
    extern void test_can_sniffer_hard_30s_timeout_without_hu_stop(void);
    extern void test_can_sniffer_53_id_bsi_burst_and_noisy_stress(void);
    extern void test_can_sniffer_over_64_ids_tracks_late_0x0a4(void);
    extern void test_fail_silent_qualification_and_fault_relock(void);
    extern void test_peugeot_407_rd4_3s_disconnect_watchdog_aborts_21f_and_isotp(void);
    extern void test_peugeot_407_hu_disconnect_fascia_3e5_and_sniffer_watchdog(void);
    extern void test_peugeot_407_stalk_media_keys_suppressed_on_tuner_and_cd(void);
    RUN_TEST(test_can_sniffer_0xd0_start_stop_and_ack);
    RUN_TEST(test_can_sniffer_dedup_and_delta_trigger);
    RUN_TEST(test_can_sniffer_tx_logging_and_filter_bypass);
    RUN_TEST(test_can_sniffer_pacing_and_summary_flush);
    RUN_TEST(test_can_sniffer_suppresses_hu_actions_locks_acc_and_lights);
    RUN_TEST(test_can_sniffer_hard_30s_timeout_without_hu_stop);
    RUN_TEST(test_can_sniffer_53_id_bsi_burst_and_noisy_stress);
    RUN_TEST(test_can_sniffer_over_64_ids_tracks_late_0x0a4);
    RUN_TEST(test_fail_silent_qualification_and_fault_relock);
    RUN_TEST(test_peugeot_407_rd4_3s_disconnect_watchdog_aborts_21f_and_isotp);
    RUN_TEST(test_peugeot_407_hu_disconnect_fascia_3e5_and_sniffer_watchdog);
    RUN_TEST(test_peugeot_407_stalk_media_keys_suppressed_on_tuner_and_cd);

    return UNITY_END();
}

