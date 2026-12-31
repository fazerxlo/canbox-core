#include "core/canbox_config.h"
typedef int canbox_unused_tu_t;

#if CANBOX_HAS_PROFILE_PSA

#include "core/vehicle_profile.h"
#include "core/can_router.h"
#include "profiles/peugeot_407.h"
#include "profiles/psa_source_arbiter.h"
#include "protocols/hu_protocol.h"
#include <string.h>

static inline uint16_t read_be16_local(const uint8_t *d) {
    return ((uint16_t)d[0] << 8) | (uint16_t)d[1];
}

static vehicle_state_t *s_active_state_for_stalk = 0;
static vehicle_state_t *s_active_state_for_console = 0;

static void stalk_key_cb(uint8_t key_id, uint8_t state) {
    if (!s_active_state_for_stalk) return;

    if (state == 0) {
        if (key_id != PSA_STALK_KEY_SCROLL_UP && key_id != PSA_STALK_KEY_SCROLL_DOWN) {
            s_active_state_for_stalk->wheel.active_key = WHEEL_KEY_NONE;
            s_active_state_for_stalk->wheel.press_state = 0;
        }
        return;
    }

    const psa_source_arbiter_t *arb = psa_source_arbiter_get_context();
    bool suppress_media_track = (arb != NULL &&
        (arb->actual_rd4_source == PSA_RD4_SRC_TUNER ||
         arb->actual_rd4_source == PSA_RD4_SRC_CD));

    switch (key_id) {
        case PSA_STALK_KEY_VOL_UP:
            s_active_state_for_stalk->wheel.active_key = WHEEL_KEY_VOL_UP;
            break;
        case PSA_STALK_KEY_VOL_DOWN:
            s_active_state_for_stalk->wheel.active_key = WHEEL_KEY_VOL_DOWN;
            break;
        case PSA_STALK_KEY_NEXT:
            s_active_state_for_stalk->wheel.active_key = suppress_media_track ? WHEEL_KEY_NONE : WHEEL_KEY_NEXT;
            break;
        case PSA_STALK_KEY_PREV:
            s_active_state_for_stalk->wheel.active_key = suppress_media_track ? WHEEL_KEY_NONE : WHEEL_KEY_PREV;
            break;
        case PSA_STALK_KEY_SCROLL_UP:
            s_active_state_for_stalk->wheel.active_key = suppress_media_track ? WHEEL_KEY_NONE : WHEEL_KEY_SCROLL_UP;
            break;
        case PSA_STALK_KEY_SCROLL_DOWN:
            s_active_state_for_stalk->wheel.active_key = suppress_media_track ? WHEEL_KEY_NONE : WHEEL_KEY_SCROLL_DOWN;
            break;
        case PSA_STALK_KEY_SRC:
            s_active_state_for_stalk->wheel.active_key = WHEEL_KEY_SRC;
            break;
        case PSA_STALK_KEY_MUTE:
            s_active_state_for_stalk->wheel.active_key = WHEEL_KEY_MUTE;
            break;
        case PSA_STALK_KEY_TEL_ANSWER:
            s_active_state_for_stalk->wheel.active_key = WHEEL_KEY_PHONE_ACCEPT;
            break;
        case PSA_STALK_KEY_TEL_HANGUP:
            s_active_state_for_stalk->wheel.active_key = WHEEL_KEY_PHONE_HANGUP;
            break;
        case PSA_STALK_KEY_TRIP:
            s_active_state_for_stalk->wheel.active_key = WHEEL_KEY_TRIP;
            break;
        case PSA_STALK_KEY_LEFT_TIP:
            s_active_state_for_stalk->wheel.active_key = WHEEL_KEY_STALK_LEFT;
            break;
        default:
            s_active_state_for_stalk->wheel.active_key = WHEEL_KEY_NONE;
            break;
    }
    if (s_active_state_for_stalk->wheel.active_key == WHEEL_KEY_NONE) {
        s_active_state_for_stalk->wheel.press_state = 0;
    } else {
        s_active_state_for_stalk->wheel.press_state = (state != 0) ? 1 : 0;
    }
}

static void console_key_cb(uint8_t key_id, uint8_t state) {
    if (!s_active_state_for_console) return;

    s_active_state_for_console->panel_key.key_code = (state != 0) ? key_id : 0;
    s_active_state_for_console->panel_key.press_state = state;
}

static void psa_decode_stalk_0x21f_profile(const can_frame_t *frame, vehicle_state_t *state) {
    if (frame->dlc < 2) return;
    s_active_state_for_stalk = state;
    psa_decode_stalk_0x21f(frame->data, frame->dlc, stalk_key_cb);
}

static void psa_decode_console_0x3e5_profile(const can_frame_t *frame, vehicle_state_t *state) {
    if (frame->dlc < 6) return;
    s_active_state_for_console = state;
    psa_decode_console_0x3e5(frame->data, frame->dlc, console_key_cb);
}

static bool s_reverse_from_0f6 = false;
static bool s_reverse_from_036 = false;
static bool s_have_0f6 = false;
static bool s_ignition_from_0f6 = false;

static inline void psa_update_derived_power_state(vehicle_state_t *state);

static void psa_decode_bsi_slow_0x0f6(const can_frame_t *frame, vehicle_state_t *state) {
    if (frame->dlc >= 8) {
        psa_bsi_process_can_0x0f6(state, frame->data, frame->dlc);
        s_have_0f6 = true;
        s_ignition_from_0f6 = state->ignition_on;

        s_reverse_from_0f6 = (frame->data[7] & (1 << 7)) != 0;
        state->reverse_gear = s_reverse_from_0f6;

        psa_update_derived_power_state(state);
    }
}

/* PSA Comfort CAN 0x10B: BSI-routed steering wheel angle (0.1 deg, signed BE, +Left / -Right) */
static void psa_decode_steering_angle_0x10b_profile(const can_frame_t *frame, vehicle_state_t *state) {
    if (frame->dlc < 4) return;
    /* Byte 3 (IS_DAT_VOL / CAPT_VOL status):
     *   Bit 7   (0x80): SENS_ROT_VOL (0 = CCW/stationary, 1 = CW)
     *   Bit 6:3 (0x78): CODE_DEFAUT_VOL (4-bit sensor fault code; 0 = OK)
     *   Bit 2:0 (0x07): TRIM_VOL / CALIBRATION_VOL / ETAT_CAPT_VOL
     *                   (0x07 on healthy Peugeot 407; 0x00 on synthetic benches)
     * Reject only genuine fault bits in Bits 6:3, accepting real-car 0x07 / 0x87 and synthetic 0x00. */
    if ((frame->data[3] & 0x78U) != 0U) return;

    int16_t raw_deci_deg = (int16_t)read_be16_local(&frame->data[0]);
    if (raw_deci_deg == (int16_t)0x7FFF) return; /* Invalid sentinel */

    state->steering_angle_deg = (int16_t)(raw_deci_deg / 10);
}

static void psa_decode_wheel_keys_0x128(const can_frame_t *frame, vehicle_state_t *state) {
    /* PSA CAN 0x128 (SIGNALISATION_COMBINES) carries instrument cluster warning and
     * exterior lighting indicator lamps. Steering wheel / stalk keys are decoded
     * exclusively from 0x21F and 0x221 so periodic 0x128 frames never overwrite held keys. */
    if (frame->dlc >= 1) {
        /* Byte 0 Bit 5 (0x20): Parking brake / handbrake warning lamp (1=pulled, 0=released) */
        state->handbrake = (frame->data[0] & (1U << 5)) != 0;
        /* Byte 0 Bit 4 (0x10): Low fuel reserve warning lamp (1=low, 0=normal) */
        bool low_fuel = (frame->data[0] & (1U << 4)) != 0;
        if (low_fuel != state->fuel_low_warning) {
            state->fuel_low_warning = low_fuel;
            state->dirty.telemetry = true;
        }
    }
    if (frame->dlc >= 5) {
        uint8_t light_flags = frame->data[4];
        state->lights.side_light = (light_flags & (1 << 7)) != 0;
        state->lights.headlights = (light_flags & (1 << 6)) != 0;
        state->lights.high_beam  = (light_flags & (1 << 5)) != 0;
        state->lights.front_fog  = (light_flags & (1 << 4)) != 0;
        state->lights.rear_fog   = (light_flags & (1 << 3)) != 0;
    }
}

static bool s_prev_ignition_on = false;
static bool s_rd4_prev_powered = false;
static bool s_rd4_seen_idle    = false;
static bool s_rd4_manual_acc   = false;

static inline void psa_update_derived_power_state(vehicle_state_t *state) {
    bool rd4_present = psa_rd4_is_connected(&state->media.radio);
    bool rd4_powered = rd4_present && psa_rd4_is_powered(&state->media.radio) && !state->media.radio.sleep;

    if (!rd4_present) {
        s_rd4_seen_idle = false;
    } else if (!rd4_powered) {
        s_rd4_seen_idle = true;
    }

    // 1. Economy Mode has absolute authority -> Force OFF immediately
    if (state->economy_mode) {
        s_rd4_manual_acc = false;
        state->ignition_state = VEHICLE_IGNITION_OFF;
    }
    // 2. Ignition is ON (+APC) -> Force ON immediately
    // RD4 sleep, restart, silence, or absence is completely ignored.
    else if (state->ignition_on) {
        if (!s_prev_ignition_on || state->ignition_state != VEHICLE_IGNITION_ON) {
            state->rpm = 0;
            state->speed_kmh = 0;
            state->dirty.telemetry = true;
        }
        s_rd4_manual_acc = false;
        state->ignition_state = VEHICLE_IGNITION_ON;
    }
    // 3. Ignition is OFF
    else {
        // Falling edge: If ignition just turned OFF, cut HU power immediately
        if (s_prev_ignition_on) {
            s_rd4_manual_acc = false;
        }

        // RD4 accessory handling while parked
        if (rd4_present) {
            if (s_rd4_seen_idle && !s_rd4_prev_powered && rd4_powered) {
                // Rising edge after observed idle: User explicitly pushed RD4 power knob while key is OFF
                s_rd4_manual_acc = true;
            } else if (!rd4_powered) {
                // User pushed RD4 power knob to turn off, or RD4 entered sleep
                s_rd4_manual_acc = false;
            }
        } else {
            s_rd4_manual_acc = false;
        }

        state->ignition_state = s_rd4_manual_acc ? VEHICLE_IGNITION_ACC : VEHICLE_IGNITION_OFF;
    }

    s_prev_ignition_on = state->ignition_on;
    s_rd4_prev_powered = rd4_powered;
}

static void psa_decode_ignition_reverse_0x036(const can_frame_t *frame, vehicle_state_t *state) {
    if (frame->dlc < 2) return;

    s_reverse_from_036 = (frame->data[1] & (1 << 7)) != 0;
    state->reverse_gear = s_have_0f6 ? s_reverse_from_0f6 : s_reverse_from_036;
    /* Handbrake is decoded exclusively from 0x128 B0[5] (0x20); 0x036 B1 is always 0x00 on 407. */

    if (frame->dlc >= 3) {
        state->economy_mode = (frame->data[2] & 0x80) != 0;
    }

    if (frame->dlc >= 4) {
        state->lights.illumination = (frame->data[3] & 0x20) != 0;
        state->lights.brightness   = (frame->data[3] & 0x0F);
        uint8_t dimmer = (frame->data[3] & 0x0F);
        if (state->config.cluster_dimmer != dimmer) {
            state->config.cluster_dimmer = dimmer;
            state->dirty.config = true;
        }
    }

    if (frame->dlc >= 5) {
        uint8_t phase_vie = frame->data[4];
        uint8_t p_mode = (phase_vie >> 4) & 0x0F;
        uint8_t p_raw  = phase_vie & 0x0F;
        if (s_have_0f6) {
            /* 0x0F6 Byte 0 Bit 3 is the authoritative vehicle ground truth for +APC */
            state->ignition_on = s_ignition_from_0f6;
        } else if (phase_vie == 0x00 || (p_raw == 0x02 && p_mode == 0x00)) {
            /* 0x00: Deep sleep, 0x02: Shutdown countdown -> Ignition is definitively OFF */
            state->ignition_on = false;
        } else {
            /* Fallback for standalone/synthetic test environments without 0x0F6:
             * RT4 POWER_MODE (bits 7:4): 0x20 = Ignition ON (+APC), 0x50 = Running
             * BSI Phase de vie (raw byte or lower bits): 0x01 = Network active (+APC), 0x03 = +CAN */
            state->ignition_on = (p_mode == 0x02 || p_mode == 0x05 || p_raw == 0x01 || p_raw == 0x03);
        }
    }

    psa_update_derived_power_state(state);
}

static psa_journal_iso_tp_t s_journal_ctx;

#define PSA_DPF_DEBOUNCE_TICKS     30U  /* 30 x 100ms = 3.0 s continuous debounce */
#define PSA_DPF_MIN_COMPLETE_TICKS 600U /* 600 x 100ms = 60.0 s minimum regen for completion toast */

static bool     s_dpf_regen_active = false;
static uint8_t  s_dpf_true_ticks   = 0;
static uint8_t  s_dpf_false_ticks  = 0;
static uint16_t s_dpf_active_ticks = 0;

static void psa_dpf_reset(void) {
    s_dpf_regen_active = false;
    s_dpf_true_ticks   = 0;
    s_dpf_false_ticks  = 0;
    s_dpf_active_ticks = 0;
}

bool psa_dpf_is_active(void) {
    return s_dpf_regen_active;
}

static void psa_dpf_sync_journal(vehicle_state_t *state) {
    if (!state) return;

    uint8_t idx = CANBOX_MAX_ACTIVE_ALERTS;
    for (uint8_t i = 0; i < state->alerts.active_count && i < CANBOX_MAX_ACTIVE_ALERTS; i++) {
        if (state->alerts.active_items[i].can_alarm_id == PSA_SYNTH_ALERT_DPF_ACTIVE) {
            idx = i;
            break;
        }
    }

    if (s_dpf_regen_active) {
        if (idx == CANBOX_MAX_ACTIVE_ALERTS && state->alerts.active_count < CANBOX_MAX_ACTIVE_ALERTS) {
            vehicle_alert_item_t *slot = &state->alerts.active_items[state->alerts.active_count++];
            memset(slot, 0, sizeof(*slot));
            slot->can_alarm_id = PSA_SYNTH_ALERT_DPF_ACTIVE;
            slot->severity     = 0; /* INFO */
            slot->is_active    = true;
            slot->display_req  = true;
        }
    } else if (idx < state->alerts.active_count) {
        for (uint8_t i = idx; (uint8_t)(i + 1) < state->alerts.active_count; i++) {
            state->alerts.active_items[i] = state->alerts.active_items[i + 1];
        }
        state->alerts.active_count--;
        memset(&state->alerts.active_items[state->alerts.active_count], 0, sizeof(vehicle_alert_item_t));
    }
}

void psa_dpf_periodic_100ms(vehicle_state_t *state) {
    if (!state) return;

    if (!state->ignition_on) {
        bool was_active = s_dpf_regen_active;
        psa_dpf_reset();
        if (was_active) {
            psa_dpf_sync_journal(state);
            state->dirty.alert_journal = true;

            vehicle_alert_item_t dismiss;
            memset(&dismiss, 0, sizeof(dismiss));
            dismiss.can_alarm_id = PSA_SYNTH_ALERT_DPF_ACTIVE;
            dismiss.is_active    = false;
            dismiss.display_req  = true; /* D2 = 0x40 */
            hu_protocol_send_alert_single(&dismiss);
        }
        return;
    }

    bool have_227 = false;
    bool led_227 = false;
    bool mirror_24c = false;
    bool mirror_28c = false;
    bool relay_12d = false;
    psa_hvac_get_dpf_signals(&have_227, &led_227, &mirror_24c, &mirror_28c, &relay_12d);

    bool raw_cond = have_227 && !led_227 && (mirror_24c || mirror_28c || relay_12d) &&
                    state->ignition_on && (state->rpm > 400);

    if (!s_dpf_regen_active) {
        s_dpf_false_ticks = 0;
        if (raw_cond) {
            if (++s_dpf_true_ticks >= PSA_DPF_DEBOUNCE_TICKS) {
                s_dpf_regen_active = true;
                s_dpf_true_ticks   = 0;
                s_dpf_active_ticks = 0;

                psa_dpf_sync_journal(state);
                state->dirty.alert_journal = true;

                vehicle_alert_item_t active_toast;
                memset(&active_toast, 0, sizeof(active_toast));
                active_toast.can_alarm_id = PSA_SYNTH_ALERT_DPF_ACTIVE;
                active_toast.severity     = 0; /* INFO -> D2 = 0xC0 */
                active_toast.is_active    = true;
                active_toast.display_req  = true;
                hu_protocol_send_alert_single(&active_toast);
            }
        } else {
            s_dpf_true_ticks = 0;
        }
    } else {
        if (s_dpf_active_ticks < 0xFFFFU) {
            s_dpf_active_ticks++;
        }
        s_dpf_true_ticks = 0;
        if (!raw_cond) {
            if (++s_dpf_false_ticks >= PSA_DPF_DEBOUNCE_TICKS) {
                uint16_t duration_ticks = s_dpf_active_ticks;
                s_dpf_regen_active = false;
                s_dpf_false_ticks  = 0;
                s_dpf_active_ticks = 0;

                psa_dpf_sync_journal(state);
                state->dirty.alert_journal = true;

                vehicle_alert_item_t dismiss;
                memset(&dismiss, 0, sizeof(dismiss));
                dismiss.can_alarm_id = PSA_SYNTH_ALERT_DPF_ACTIVE;
                dismiss.is_active    = false;
                dismiss.display_req  = true; /* D2 = 0x40 */
                hu_protocol_send_alert_single(&dismiss);

                if (state->ignition_on && duration_ticks >= PSA_DPF_MIN_COMPLETE_TICKS) {
                    vehicle_alert_item_t done_toast;
                    memset(&done_toast, 0, sizeof(done_toast));
                    done_toast.can_alarm_id = PSA_SYNTH_ALERT_DPF_DONE;
                    done_toast.severity     = 0; /* INFO -> D2 = 0xC0 */
                    done_toast.is_active    = true;
                    done_toast.display_req  = true;
                    hu_protocol_send_alert_single(&done_toast);
                }
            }
        } else {
            s_dpf_false_ticks = 0;
        }
    }
}

static void psa_decode_alert_message_0x1a1_profile(const can_frame_t *frame, vehicle_state_t *state) {
    if (!frame || !state) return;
    psa_decode_alert_message_0x1a1(frame->data, frame->dlc, &state->alerts.realtime_alert);
    state->dirty.alert_realtime = true;
}

static void psa_decode_gauges_0x161_profile(const can_frame_t *frame, vehicle_state_t *state) {
    if (!frame || !state) return;
    psa_bsi_process_can_0x161(state, frame->data, frame->dlc);
}

static void psa_decode_maint_0x3a7_profile(const can_frame_t *frame, vehicle_state_t *state) {
    if (!frame || !state) return;
    psa_maint_process_can_0x3a7(state, frame->data, frame->dlc);
}

static void psa_decode_alert_journal_0x120_profile(const can_frame_t *frame, vehicle_state_t *state) {
    if (!frame || !state) return;
    vehicle_alert_item_t items[CANBOX_MAX_ACTIVE_ALERTS] = {0};
    uint8_t count = 0;
    if (psa_process_journal_0x120(&s_journal_ctx, frame->data, frame->dlc, items, &count)) {
        memcpy(state->alerts.active_items, items, sizeof(items));
        state->alerts.active_count = count;
        psa_dpf_sync_journal(state);
        state->dirty.alert_journal = true;
    }
}

static void psa_decode_etat_autoradio_0x165_profile(const can_frame_t *frame, vehicle_state_t *state) {
    if (!frame || !state) return;
    psa_rd4_decode_frame(frame, state);
    psa_update_derived_power_state(state);
}

static void psa_decode_config_0x361_profile(const can_frame_t *frame, vehicle_state_t *state) {
    (void)state;
    if (!frame || frame->dlc < 6) return;

    uint8_t old_feat1[2], old_feat2[8];
    psa_car_config_get_feature_enables(old_feat1, old_feat2);

    psa_decode_config_0x361(frame->data, frame->dlc);

    uint8_t new_feat1[2], new_feat2[8];
    psa_car_config_get_feature_enables(new_feat1, new_feat2);

    if (memcmp(old_feat1, new_feat1, 2) != 0 || memcmp(old_feat2, new_feat2, 8) != 0) {
        hu_protocol_send_feature_enables(new_feat1, new_feat2);
    }
}

static void psa_decode_mdf_presence_profile(const can_frame_t *frame, vehicle_state_t *state) {
    (void)frame;
    (void)state;
    psa_car_config_notify_mdf_seen();
}

static void psa_decode_bsi_profiles_0x260_profile(const can_frame_t *frame, vehicle_state_t *state) {
    if (!frame || !state || frame->dlc < 8) return;
    /* Profile 1 valid: B0[2]==0 (valid), B0[1:0]==1 (Profile 1) */
    if ((frame->data[0] & 0x07U) != 0x01U) return;

    psa_car_config_update_from_bsi(frame->data, frame->dlc);
    vehicle_config_t prev_cfg = state->config;
    psa_car_config_get_cached(&state->config);
    if (memcmp(&prev_cfg, &state->config, sizeof(vehicle_config_t)) != 0) {
        state->dirty.config = true;
    }
}

static const profile_can_rule_t s_psa_rules[] = {
    { PSA_CAN_ID_REVERSE_IGNITION,   psa_decode_ignition_reverse_0x036 },
    { PSA_CAN_ID_TEXTE_RADIO,        psa_rd4_decode_frame },
    { PSA_CAN_ID_RADAR_0E1,          psa_radar_decode_frame },
    { PSA_CAN_ID_BSI_SLOW_DATA,      psa_decode_bsi_slow_0x0f6 },
    { PSA_CAN_ID_STEERING_SAS_10B,   psa_decode_steering_angle_0x10b_profile },
    { PSA_CAN_ID_STALK_21F,          psa_decode_stalk_0x21f_profile },
    { PSA_CAN_ID_CONSOLE_3E5,        psa_decode_console_0x3e5_profile },
    { PSA_CAN_ID_ALERT_JOURNAL,      psa_decode_alert_journal_0x120_profile },
    { PSA_CAN_ID_STATION_LIST_125,   psa_rd4_decode_frame },
    { PSA_CAN_ID_COMBINE_128,        psa_decode_wheel_keys_0x128 },
    { PSA_CAN_ID_BSI_CLIM_12D,       psa_hvac_decode_frame },
    { PSA_CAN_ID_BSI_GAUGES,         psa_decode_gauges_0x161_profile },
    { PSA_CAN_ID_MAINTENANCE_3A7,    psa_decode_maint_0x3a7_profile },
    { PSA_CAN_ID_ETAT_AUTORADIO,     psa_decode_etat_autoradio_0x165_profile },
    { PSA_CAN_ID_ALERT_MESSAGE,      psa_decode_alert_message_0x1a1_profile },
    { PSA_CAN_ID_RD4_VOLUME,         psa_rd4_decode_frame },
    { PSA_CAN_ID_FAST_DYNAMIC,       psa_engine_decode_frame },
    { PSA_CAN_ID_CLIMATE_HVAC,       psa_hvac_decode_frame },
    { PSA_CAN_ID_ETAT_CLIMAV_1E3,    psa_hvac_decode_frame },
    { PSA_CAN_ID_RD4_AUDIO_SETTINGS, psa_rd4_decode_frame },
    { PSA_CAN_ID_DOORS_BODY_220,     psa_doors_decode_frame },
    { PSA_CAN_ID_TRIP_INSTANT,       psa_trip_decode_frame },
    { PSA_CAN_ID_ETAT_TUNER,         psa_rd4_decode_frame },
    { PSA_CAN_ID_SWITCH_LEDS_227,    psa_hvac_decode_frame },
    { PSA_CAN_ID_DOOR_ECU_L_24C,     psa_hvac_decode_frame },
    { PSA_CAN_ID_DOOR_ECU_R_28C,     psa_hvac_decode_frame },
    { PSA_CAN_ID_INFO_TUNER,         psa_rd4_decode_frame },
    { PSA_CAN_ID_TRIP2_ODB,          psa_trip_decode_frame },
    { PSA_CAN_ID_TRIP1_ODB,          psa_trip_decode_frame },
    { PSA_CAN_ID_NOM_STATION,        psa_rd4_decode_frame },
    { PSA_CAN_ID_TPMS_STATUS_1E1,    psa_tpms_decode_frame },
    { PSA_CAN_ID_TPMS_PRESSURES_3A1, psa_tpms_decode_frame },
    { PSA_CAN_ID_BSI_PERSO_361,      psa_decode_config_0x361_profile },
    { PSA_CAN_ID_BSI_PROFILES_260,   psa_decode_bsi_profiles_0x260_profile },
    { PSA_CAN_ID_CD_TRAY_325,        psa_rd4_decode_frame },
    { PSA_CAN_ID_CD_DISC_INFO_365,   psa_rd4_decode_frame },
    { PSA_CAN_ID_CD_PLAY_3A5,        psa_rd4_decode_frame },
    { PSA_CAN_ID_CD_CHANGER,         psa_rd4_decode_frame },
    { PSA_CAN_ID_MDF_STATUS_0DF,     psa_decode_mdf_presence_profile },
    { PSA_CAN_ID_BSI_PERSO_REQ_15B,  psa_decode_mdf_presence_profile },
    { PSA_CAN_ID_MDF_TRIP_CMD_167,   psa_decode_mdf_presence_profile },
    { PSA_CAN_ID_MDF_CLIM_REQ_1ED,   psa_decode_mdf_presence_profile },
    { PSA_CAN_ID_MDF_TRIP_3F6,       psa_decode_mdf_presence_profile },
    { PSA_CAN_ID_MDF_DIAG_525,       psa_decode_mdf_presence_profile },
};

void psa_on_rd4_disconnect(vehicle_state_t *state) {
    s_rd4_seen_idle    = false;
    s_rd4_prev_powered = false;
    s_rd4_manual_acc   = false;
    if (state != NULL) {
        psa_update_derived_power_state(state);
    }
}

static void psa_on_bus_sleep(void) {
    s_prev_ignition_on = false;
    s_rd4_prev_powered = false;
    s_rd4_seen_idle    = false;
    s_rd4_manual_acc   = false;
    psa_hvac_init();
    psa_dpf_reset();
    psa_rd4_reset_isotp();
    psa_source_arbiter_abort_on_rd4_disconnect();
}

static void psa_init(void) {
    s_reverse_from_0f6 = false;
    s_reverse_from_036 = false;
    s_have_0f6         = false;
    s_ignition_from_0f6 = false;
    s_prev_ignition_on = false;
    s_rd4_prev_powered = false;
    s_rd4_seen_idle    = false;
    s_rd4_manual_acc   = false;
    psa_hvac_init();
    psa_dpf_reset();
    psa_stalk_init(NULL);
    psa_console_init(NULL);
    psa_journal_iso_tp_init(&s_journal_ctx);
    psa_rd4_media_init(NULL, NULL);
    psa_tpms_init(NULL);
    psa_car_config_init();
    psa_trip_init();
}

static bool psa_reset_trip(uint8_t trip_index) {
    if (can_router_is_bus_sleeping()) {
        return false;
    }
    return psa_trip_send_reset(trip_index) == HAL_STATUS_OK;
}

static bool psa_query_alerts(void) {
    if (can_router_is_bus_sleeping()) {
        return false;
    }
    can_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.id = PSA_CAN_ID_ALERT_QUERY;
    frame.dlc = 8;
    frame.data[0] = 0x01;
    frame.data[1] = 0x01;
    return hal_can_send(&frame) == HAL_STATUS_OK;
}

static bool psa_set_car_config(uint8_t cmd_id, uint8_t setting_id, uint8_t value, vehicle_config_t *cfg) {
    if (can_router_is_bus_sleeping()) {
        return false;
    }
    hal_status_t status = psa_car_config_apply_downlink(cmd_id, setting_id, value);
    if (status == HAL_STATUS_OK && cfg) {
        psa_car_config_get_cached(cfg);
    }
    return status == HAL_STATUS_OK;
}

const vehicle_profile_t g_profile_psa = {
    .id             = VEHICLE_PROFILE_PSA_2004,
    .name           = "PSA CAN2004/CAN2010 (Peugeot 407)",
    .default_baud   = CAN_BAUD_125K,
    .rules          = s_psa_rules,
    .rule_count     = sizeof(s_psa_rules) / sizeof(s_psa_rules[0]),
    .init           = psa_init,
    .on_bus_sleep   = psa_on_bus_sleep,
    .reset_trip     = psa_reset_trip,
    .query_alerts   = psa_query_alerts,
    .set_car_config = psa_set_car_config
};

#endif /* CANBOX_HAS_PROFILE_PSA */
