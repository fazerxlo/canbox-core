#include "core/canbox_config.h"
typedef int canbox_unused_tu_t;

#if CANBOX_HAS_PROFILE_PSA

#include "profiles/psa_source_arbiter.h"
#include "profiles/peugeot_407.h"
#include "core/can_router.h"
#include "protocols/hu_protocol.h"
#include "hal/hal_can.h"
#include "hal/hal_uart.h"
#include "hal/hal_system.h"
#include <string.h>

static psa_source_arbiter_t s_arbiter;
static uint8_t s_stalk_rotary_cnt = 0;
static uint32_t s_target_reached_tick_ms = 0;
static uint32_t s_last_station_list_scroll_ms = 0;

typedef enum {
    STATION_LIST_SCROLL_IDLE = 0,
    STATION_LIST_SCROLL_ACTIVE
} psa_station_scroll_state_t;

static psa_station_scroll_state_t s_scroll_state = STATION_LIST_SCROLL_IDLE;
static bool s_fascia_key_active = false;
static uint8_t s_fascia_key_hold_ticks = 0;
static uint32_t s_fascia_key_press_ms = 0;

/* Non-blocking timers (CASE-005) */
static bool s_stalk_release_pending = false;
static uint32_t s_stalk_release_due_ms = 0;
static bool s_next_pulse_pending = false;
static uint32_t s_next_pulse_due_ms = 0;
static uint8_t s_preset_steps_remaining = 0;
static int8_t s_preset_step_dir = 0;
static uint8_t s_preset_target = 0;
static uint32_t s_preset_next_step_due_ms = 0;

/* Back-to-back 0x84 push deduplication (DEF-13) */
#define PSA_RD4_REDUNDANT_PUSH_DEDUPE_MS 50u
static bool s_last_push_valid = false;
static uint8_t s_last_push_source = 0;
static uint32_t s_last_push_ms = 0;

static void psa_source_arbiter_push_state(uint8_t source, bool allow_dedupe) {
    uint32_t now = hal_get_tick_ms();
    if (allow_dedupe && s_last_push_valid && s_last_push_source == source &&
        (uint32_t)(now - s_last_push_ms) < PSA_RD4_REDUNDANT_PUSH_DEDUPE_MS) {
        return;
    }
    s_last_push_valid = true;
    s_last_push_source = source;
    s_last_push_ms = now;
    can_router_push_radio_and_media_state();
}

static bool psa_source_arbiter_can_tx_rd4(void) {
    if (can_router_is_bus_sleeping()) {
        return false;
    }
    const vehicle_state_t *st = can_router_get_state();
    return (st != NULL && st->media.radio.present);
}

void psa_source_arbiter_init(void) {
    memset(&s_arbiter, 0, sizeof(s_arbiter));
    s_arbiter.sync_state = SRC_SYNC_IDLE;
    s_stalk_rotary_cnt = 0;
    s_target_reached_tick_ms = 0;
    s_last_station_list_scroll_ms = 0;
    s_scroll_state = STATION_LIST_SCROLL_IDLE;
    s_fascia_key_active = false;
    s_fascia_key_hold_ticks = 0;
    s_fascia_key_press_ms = 0;
    s_stalk_release_pending = false;
    s_stalk_release_due_ms = 0;
    s_next_pulse_pending = false;
    s_next_pulse_due_ms = 0;
    s_preset_steps_remaining = 0;
    s_preset_step_dir = 0;
    s_preset_target = 0;
    s_preset_next_step_due_ms = 0;
    s_last_push_valid = false;
    s_last_push_source = 0;
    s_last_push_ms = 0;
}

void psa_source_arbiter_abort_on_rd4_disconnect(void) {
    s_arbiter.sync_state = SRC_SYNC_IDLE;
    s_arbiter.actual_rd4_source = 0;
    s_arbiter.reported_hu_source = 0;
    s_arbiter.target_source = 0;
    s_arbiter.last_pulse_source = 0;
    s_arbiter.retry_count = 0;
    s_arbiter.pending_station_list_trigger = false;
    s_arbiter.user_override_non_hu = false;
    s_scroll_state = STATION_LIST_SCROLL_IDLE;
    s_target_reached_tick_ms = 0;
    s_stalk_release_pending = false;
    s_next_pulse_pending = false;
    s_preset_steps_remaining = 0;
    s_last_push_valid = false;
}

const psa_source_arbiter_t *psa_source_arbiter_get_context(void) {
    return &s_arbiter;
}

uint8_t psa_source_mode_to_arbiter(uint8_t source_mode) {
    if (source_mode < 0x20) return PSA_RD4_SRC_TUNER;
    if (source_mode == 0x20 || source_mode == 0x30) return PSA_RD4_SRC_CD;
    if (source_mode == 0x31) return PSA_RD4_SRC_CDC;
    if (source_mode == 0x40 || source_mode == 0x41 || source_mode == 0x33 || source_mode == 0x34) return PSA_RD4_SRC_AUX;
    return 0;
}

#define PSA_RD4_MAX_SWITCH_RETRIES      8
#define PSA_RD4_WAIT_CONFIRM_TIMEOUT_MS 650
#define PSA_RD4_POST_CHANGE_SETTLE_MS   150
#define PSA_RD4_POST_TARGET_SETTLE_MS   400

void psa_source_arbiter_update_stalk_rotary(uint8_t rotary_cnt) {
    s_stalk_rotary_cnt = rotary_cnt;
}

uint8_t psa_source_arbiter_get_stalk_rotary(void) {
    return s_stalk_rotary_cnt;
}

static bool psa_rd4_is_source(uint8_t target_source, const vehicle_radio_t *radio) {
    if (!radio) return false;
    switch (target_source) {
        case PSA_RD4_SRC_TUNER:
            return (radio->source_mode < 0x20 && radio->power_status != 0);
        case PSA_RD4_SRC_CD:
            return ((radio->source_mode == 0x20 || radio->source_mode == 0x30) && radio->power_status != 0);
        case PSA_RD4_SRC_CDC:
            return (radio->source_mode == 0x31 && radio->power_status != 0);
        case PSA_RD4_SRC_AUX:
            return ((radio->source_mode == 0x40 || radio->source_mode == 0x41 ||
                     radio->source_mode == 0x33 || radio->source_mode == 0x34) && radio->power_status != 0);
        default:
            return false;
    }
}

static void psa_source_arbiter_send_stalk_release(void) {
    if (!psa_source_arbiter_can_tx_rd4()) {
        return;
    }
    can_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.id = PSA_CAN_ID_STALK_21F;
    frame.dlc = 3;
    frame.data[0] = 0x00;
    frame.data[1] = s_stalk_rotary_cnt;
    frame.data[2] = 0x00;
    hal_can_send(&frame);
}

static void psa_source_arbiter_pulse_key(uint8_t key_mask) {
    if (!psa_source_arbiter_can_tx_rd4()) {
        return;
    }
    can_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.id = PSA_CAN_ID_STALK_21F;
    frame.dlc = 3;
    frame.data[0] = key_mask;
    frame.data[1] = s_stalk_rotary_cnt;
    frame.data[2] = 0x00;
    hal_can_send(&frame);

    s_stalk_release_pending = true;
    s_stalk_release_due_ms = hal_get_tick_ms() + STALK_PRESS_DURATION_MS;
}

static void psa_source_arbiter_pulse_source(void) {
    psa_source_arbiter_pulse_key(0x02);
}

static void psa_source_arbiter_send_rotary_step(int8_t step) {
    if (!psa_source_arbiter_can_tx_rd4()) return;

    if (step > 0) {
        s_stalk_rotary_cnt = (uint8_t)(s_stalk_rotary_cnt + 1);
    } else if (step < 0) {
        s_stalk_rotary_cnt = (uint8_t)(s_stalk_rotary_cnt - 1);
    }

    can_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.id = PSA_CAN_ID_STALK_21F;
    frame.dlc = 3;
    frame.data[0] = 0x00;
    frame.data[1] = s_stalk_rotary_cnt;
    frame.data[2] = 0x00;
    hal_can_send(&frame);
}

static void psa_source_arbiter_execute_station_list_scroll(void) {
    if (!psa_source_arbiter_can_tx_rd4()) {
        return;
    }
    uint32_t now = hal_get_tick_ms();
    if (s_last_station_list_scroll_ms != 0 && (now - s_last_station_list_scroll_ms) < 2000) {
        return;
    }
    s_last_station_list_scroll_ms = (now != 0) ? now : 1;

    /* Rotate once UP to trigger station list; hardware/RD4 handles return */
    psa_source_arbiter_send_rotary_step(+1);
    s_scroll_state = STATION_LIST_SCROLL_IDLE;
}

void psa_source_arbiter_process_can_0x225(uint8_t preset_slot, uint16_t freq_0_1mhz) {
    (void)preset_slot;
    (void)freq_0_1mhz;
}

bool psa_source_arbiter_is_station_scroll_in_progress(void) {
    return (s_scroll_state != STATION_LIST_SCROLL_IDLE);
}

static void psa_source_arbiter_check_pending_station_list(void) {
    if (s_arbiter.pending_station_list_trigger) {
        s_arbiter.pending_station_list_trigger = false;
        if (s_arbiter.actual_rd4_source == PSA_RD4_SRC_TUNER) {
            psa_source_arbiter_execute_station_list_scroll();
        }
    }
}

void psa_source_arbiter_process_can_0x165(uint8_t source_mode, uint8_t power_status) {
    if (power_status == 0 || source_mode == 0xFF) {
        s_arbiter.actual_rd4_source = 0;
        if (s_arbiter.sync_state == SRC_SYNC_WAIT_CONFIRM || s_arbiter.sync_state == SRC_SYNC_SEEKING) {
            s_arbiter.last_pulse_source = 0;
            s_arbiter.state_timer_ms = hal_get_tick_ms();
        } else {
            s_arbiter.sync_state = SRC_SYNC_IDLE;
            s_arbiter.target_source = 0;
            s_arbiter.retry_count = 0;
            s_arbiter.reported_hu_source = 0;
        }
        s_arbiter.pending_station_list_trigger = false;
        s_scroll_state = STATION_LIST_SCROLL_IDLE;
        s_arbiter.user_override_non_hu = false;
        s_target_reached_tick_ms = 0;
        return;
    }

    uint8_t new_source = psa_source_mode_to_arbiter(source_mode);
    if (new_source == 0) return;
    if (new_source != PSA_RD4_SRC_TUNER) {
        s_scroll_state = STATION_LIST_SCROLL_IDLE;
    }

    if (s_arbiter.reported_hu_source == 0 && s_arbiter.sync_state == SRC_SYNC_IDLE) {
        s_arbiter.actual_rd4_source = new_source;
        s_arbiter.reported_hu_source = new_source;
        s_arbiter.sync_state = SRC_SYNC_IDLE;
        s_target_reached_tick_ms = 0;
        psa_source_arbiter_check_pending_station_list();
        return;
    }

    uint8_t prev_rd4_source = s_arbiter.actual_rd4_source;
    s_arbiter.actual_rd4_source = new_source;

    switch (s_arbiter.sync_state) {
        case SRC_SYNC_IDLE:
            if (new_source != s_arbiter.reported_hu_source) {
                if (s_target_reached_tick_ms != 0) {
                    if ((hal_get_tick_ms() - s_target_reached_tick_ms) < PSA_RD4_POST_TARGET_SETTLE_MS) {
                        break;
                    }
                    s_target_reached_tick_ms = 0;
                }
                s_arbiter.sync_state = SRC_SYNC_PHYSICAL_DEBOUNCE;
                s_arbiter.state_timer_ms = hal_get_tick_ms();
                s_arbiter.user_override_non_hu = (new_source != PSA_RD4_SRC_AUX);
            }
            break;

        case SRC_SYNC_PHYSICAL_DEBOUNCE:
            if (new_source != prev_rd4_source) {
                s_arbiter.state_timer_ms = hal_get_tick_ms();
            }
            s_arbiter.user_override_non_hu = (new_source != PSA_RD4_SRC_AUX);
            break;

        case SRC_SYNC_WAIT_CONFIRM:
        case SRC_SYNC_SEEKING:
            if (new_source == s_arbiter.last_pulse_source) {
                break;
            }

            if (new_source == s_arbiter.target_source) {
                s_next_pulse_pending = false;
                s_arbiter.reported_hu_source = new_source;
                s_arbiter.target_source = 0;
                s_arbiter.retry_count = 0;
                s_arbiter.sync_state = SRC_SYNC_IDLE;
                psa_source_arbiter_push_state(new_source, false);
                psa_source_arbiter_check_pending_station_list();
                s_target_reached_tick_ms = hal_get_tick_ms();
            } else {
                s_arbiter.retry_count++;
                if (s_arbiter.retry_count >= PSA_RD4_MAX_SWITCH_RETRIES) {
                    s_next_pulse_pending = false;
                    s_arbiter.sync_state = SRC_SYNC_IDLE;
                    s_arbiter.reported_hu_source = new_source;
                    s_arbiter.target_source = 0;
                    s_target_reached_tick_ms = 0;
                    psa_source_arbiter_push_state(new_source, false);
                    psa_source_arbiter_check_pending_station_list();
                } else {
                    uint32_t now = hal_get_tick_ms();
                    s_arbiter.last_pulse_source = new_source;
                    s_arbiter.state_timer_ms = now;
                    s_arbiter.sync_state = SRC_SYNC_SEEKING;
                    s_next_pulse_pending = true;
                    s_next_pulse_due_ms = now + PSA_RD4_POST_CHANGE_SETTLE_MS;
                }
            }
            break;
    }
}

void psa_source_arbiter_switch_source(uint8_t target_source) {
    if (s_arbiter.actual_rd4_source == target_source && s_arbiter.reported_hu_source == target_source) {
        s_next_pulse_pending = false;
        s_arbiter.sync_state = SRC_SYNC_IDLE;
        s_arbiter.target_source = 0;
        psa_source_arbiter_push_state(target_source, true);
        psa_source_arbiter_check_pending_station_list();
        return;
    }

    if (s_arbiter.sync_state != SRC_SYNC_IDLE) {
        if (s_arbiter.actual_rd4_source == target_source) {
            s_next_pulse_pending = false;
            s_arbiter.reported_hu_source = target_source;
            s_arbiter.target_source = 0;
            s_arbiter.retry_count = 0;
            s_arbiter.sync_state = SRC_SYNC_IDLE;
            psa_source_arbiter_push_state(target_source, false);
            psa_source_arbiter_check_pending_station_list();
            return;
        }
        if (s_arbiter.sync_state == SRC_SYNC_WAIT_CONFIRM || s_arbiter.sync_state == SRC_SYNC_SEEKING) {
            s_arbiter.target_source = target_source;
            return;
        }
    }

    const vehicle_state_t *state = can_router_get_state();
    if (state == NULL || !state->media.radio.present || can_router_is_bus_sleeping()) {
        s_next_pulse_pending = false;
        s_arbiter.sync_state = SRC_SYNC_IDLE;
        s_arbiter.target_source = 0;
        s_arbiter.retry_count = 0;
        s_arbiter.reported_hu_source = target_source;
        psa_source_arbiter_push_state(target_source, false);
        psa_source_arbiter_check_pending_station_list();
        return;
    }

    s_next_pulse_pending = false;
    s_arbiter.target_source = target_source;
    s_arbiter.retry_count = 0;
    s_arbiter.sync_state = SRC_SYNC_WAIT_CONFIRM;
    s_arbiter.last_pulse_source = s_arbiter.actual_rd4_source;
    s_arbiter.state_timer_ms = hal_get_tick_ms();

    psa_source_arbiter_pulse_source();

    s_arbiter.state_timer_ms = hal_get_tick_ms();
}

void psa_source_arbiter_trigger_station_list(void) {
    if (s_arbiter.sync_state != SRC_SYNC_IDLE) {
        s_arbiter.pending_station_list_trigger = true;
        return;
    }

    const vehicle_state_t *state = can_router_get_state();
    if (state != NULL && state->media.radio.source_mode < 0x20 && state->media.radio.power_status != 0) {
        psa_source_arbiter_execute_station_list_scroll();
    }
}

void psa_source_arbiter_handle_hu_cmd(uint8_t subcmd, uint8_t param) {
    switch (subcmd) {
        case 0x02: /* Audio Start / Stop */
            if (param == 0x01) {
                if (!s_arbiter.user_override_non_hu && s_arbiter.sync_state != SRC_SYNC_PHYSICAL_DEBOUNCE) {
                    psa_source_arbiter_switch_source(PSA_RD4_SRC_AUX);
                }
            } else if (param == 0x00) {
                s_arbiter.user_override_non_hu = false;
            }
            break;

        case 0x03: /* Switch RD4 Source (0x01=Tuner, 0x02=Internal CD, 0x03/0x04=Line In 1 / AUX 1) */
            s_arbiter.user_override_non_hu = false;
            if (param == 0x01) {
                psa_source_arbiter_switch_source(PSA_RD4_SRC_TUNER);
            } else if (param == 0x02) {
                psa_source_arbiter_switch_source(PSA_RD4_SRC_CD);
            } else if (param == 0x03 || param == 0x04) {
                psa_source_arbiter_switch_source(PSA_RD4_SRC_AUX);
            }
            break;

        default:
            break;
    }
}

static void psa_source_arbiter_select_preset(uint8_t target_preset) {
    if (target_preset < 1 || target_preset > 6) {
        return;
    }
    if (!psa_source_arbiter_can_tx_rd4()) {
        return;
    }

    s_preset_steps_remaining = 0;

    const vehicle_state_t *st = can_router_get_state();
    uint8_t current_preset = (st != NULL) ? st->media.radio.preset_slot : 0;

    if (current_preset == 0) {
        /* In manual tuning mode, emit 1 rotary click first to lock into preset ring (Preset 1) */
        psa_source_arbiter_send_rotary_step(+1);
        current_preset = 1;

        int8_t diff = (int8_t)target_preset - (int8_t)current_preset;
        if (diff < 0) {
            diff = (int8_t)(diff + 6);
        }
        uint8_t delta = (uint8_t)diff;
        if (delta > 0) {
            s_preset_step_dir = (delta <= 3) ? +1 : -1;
            s_preset_steps_remaining = (delta <= 3) ? delta : (uint8_t)(6 - delta);
            s_preset_target = target_preset;
            s_preset_next_step_due_ms = hal_get_tick_ms() + STALK_PRESS_DURATION_MS;
        }
        return;
    }

    if (current_preset == target_preset) {
        return;
    }

    int8_t diff = (int8_t)target_preset - (int8_t)current_preset;
    if (diff < 0) {
        diff = (int8_t)(diff + 6);
    }
    uint8_t delta = (uint8_t)diff;
    if (delta == 0) {
        return;
    }

    int8_t step_dir = (delta <= 3) ? +1 : -1;
    uint8_t steps = (delta <= 3) ? delta : (uint8_t)(6 - delta);

    /* Emit the first step immediately; pace any remaining steps non-blockingly */
    psa_source_arbiter_send_rotary_step(step_dir);
    if (steps > 1) {
        s_preset_step_dir = step_dir;
        s_preset_steps_remaining = (uint8_t)(steps - 1);
        s_preset_target = target_preset;
        s_preset_next_step_due_ms = hal_get_tick_ms() + STALK_PRESS_DURATION_MS;
    }
}

void psa_source_arbiter_handle_f1_cmd(uint8_t type, uint8_t param) {
    if (!psa_source_arbiter_can_tx_rd4()) {
        return;
    }

    switch (type) {
        case 0x01: /* STEP_DOWN */
        case 0x03: /* SEEK_DOWN */
        case 0x05: /* FAST_REWIND */
        case 0x11: /* CD_PREV */
            psa_source_arbiter_pulse_key(0x40); /* Prev Track / Seek- */
            break;

        case 0x02: /* STEP_UP */
        case 0x04: /* SEEK_UP */
        case 0x06: /* FAST_FORWARD */
        case 0x10: /* CD_NEXT */
            psa_source_arbiter_pulse_key(0x80); /* Next Track / Seek+ */
            break;

        case 0x09: /* BAND_CYCLE */
            psa_source_arbiter_pulse_source();  /* Stalk Source key 0x02 */
            break;

        case 0x07: /* PRESET_SELECT (param = 1..6) */
            psa_source_arbiter_select_preset(param);
            break;

        case 0x08: /* AUTO_SCAN */
            /* Pulse seek or trigger RD4 auto-store sequence */
            psa_source_arbiter_pulse_key(0x80);
            break;

        case 0x12: /* CD_PLAY_PAUSE */
            psa_source_arbiter_pulse_key(0x0C); /* Stalk Chorded Mute */
            break;

        default:
            break;
    }
}

static void psa_source_arbiter_send_fascia_3e5(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b5) {
    if (can_router_is_bus_sleeping() || !psa_car_config_is_mdf_present()) {
        return;
    }
    can_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.id = PSA_CAN_ID_CONSOLE_3E5;
    frame.dlc = 6;
    frame.data[0] = b0;
    frame.data[1] = b1;
    frame.data[2] = b2;
    frame.data[5] = b5;
    hal_can_send(&frame);
}

void psa_source_arbiter_handle_downlink_key(uint8_t key_code, uint8_t press_state) {
    if (press_state == 0) {
        if (s_fascia_key_active) {
            s_fascia_key_active = false;
            s_fascia_key_hold_ticks = 0;
            psa_source_arbiter_send_fascia_3e5(0x00, 0x00, 0x00, 0x00);
        }
        return;
    }

    /* 1. Steering stalk / media controls -> CAN 0x21F */
    switch (key_code) {
        case 0x01: psa_source_arbiter_pulse_key(0x08); return; /* Vol+ */
        case 0x02: psa_source_arbiter_pulse_key(0x04); return; /* Vol- */
        case 0x03: psa_source_arbiter_pulse_key(0x0C); return; /* Mute */
        case 0x08: psa_source_arbiter_pulse_key(0x80); return; /* Seek+ / Next */
        case 0x09: psa_source_arbiter_pulse_key(0x40); return; /* Seek- / Prev */
        case 0x0B: /* Source */
        case 0x26: /* QF_Canbus_system forwardPanelKeyBean Src */
            psa_source_arbiter_pulse_source();
            return;
        case 0x11: psa_source_arbiter_send_rotary_step(-1); return; /* Scroll Down */
        case 0x12: psa_source_arbiter_send_rotary_step(+1); return; /* Scroll Up */
        default: break;
    }

    /* 2. RD4 / MFD fascia navigation controls -> CAN 0x3E5 (ONLY when physical MDF is present) */
    if (!psa_car_config_is_mdf_present()) {
        return;
    }

    uint8_t b0 = 0x00, b1 = 0x00, b2 = 0x00, b5 = 0x00;
    switch (key_code) {
        case 0x16:              /* QF_Canbus_system forwardPanelKeyBean Menu */
        case PSA_PANEL_KEY_MENU:/* 0x2E */
            b0 = 0x40; break;
        case PSA_PANEL_KEY_TEL: /* 0x2B */
            b0 = 0x10; break;
        case PSA_PANEL_KEY_CLIM:/* 0x28 */
            b0 = 0x01; break;
        case PSA_PANEL_KEY_TRIP:/* 0x40 */
            b1 = 0x40; break;
        case PSA_PANEL_KEY_AUDIO:/* 0x31 */
            b1 = 0x01; break;
        case PSA_PANEL_KEY_OK:  /* 0x24 (Confirm) */
            b2 = 0x40; break;
        case PSA_PANEL_KEY_ESC: /* 0x25 (Esc) */
            b2 = 0x10; break;
        case 0x27:              /* QF_Canbus_system forwardPanelKeyBean Dark */
        case PSA_PANEL_KEY_DARK:/* 0x07 */
            b2 = 0x04; break;
        case PSA_PANEL_KEY_UP:  /* 0x17 */
            b5 = 0x40; break;
        case PSA_PANEL_KEY_DOWN:/* 0x18 */
            b5 = 0x10; break;
        case PSA_PANEL_KEY_RIGHT:/* 0x1A */
            b5 = 0x04; break;
        case PSA_PANEL_KEY_LEFT:/* 0x19 */
            b5 = 0x01; break;
        default:
            return;
    }

    s_fascia_key_active = true;
    s_fascia_key_hold_ticks = 0;
    s_fascia_key_press_ms = hal_get_tick_ms();
    psa_source_arbiter_send_fascia_3e5(b0, b1, b2, b5);
}

void psa_source_arbiter_poll(uint32_t now_ms) {
    if (s_stalk_release_pending && (int32_t)(now_ms - s_stalk_release_due_ms) >= 0) {
        s_stalk_release_pending = false;
        psa_source_arbiter_send_stalk_release();
    }

    if (s_next_pulse_pending && (int32_t)(now_ms - s_next_pulse_due_ms) >= 0) {
        s_next_pulse_pending = false;
        if (s_arbiter.sync_state == SRC_SYNC_SEEKING) {
            psa_source_arbiter_pulse_source();
            s_arbiter.state_timer_ms = now_ms;
            s_arbiter.sync_state = SRC_SYNC_WAIT_CONFIRM;
        }
    }

    if (s_preset_steps_remaining > 0 && (int32_t)(now_ms - s_preset_next_step_due_ms) >= 0) {
        const vehicle_state_t *st = can_router_get_state();
        if (!psa_source_arbiter_can_tx_rd4() ||
            (st != NULL && st->media.radio.preset_slot == s_preset_target)) {
            s_preset_steps_remaining = 0;
        } else {
            psa_source_arbiter_send_rotary_step(s_preset_step_dir);
            s_preset_steps_remaining--;
            if (s_preset_steps_remaining > 0) {
                s_preset_next_step_due_ms = now_ms + STALK_PRESS_DURATION_MS;
            }
        }
    }
}

void psa_source_arbiter_tick_100ms(void) {
    uint32_t now = hal_get_tick_ms();
    psa_source_arbiter_poll(now);

    /* Stuck 0x3E5 fascia key watchdog: auto-release after 2000 ms (20 x 100ms ticks)
     * if Android HU resets/freezes/unplugs before sending key-up. */
    if (s_fascia_key_active) {
        s_fascia_key_hold_ticks++;
        if (s_fascia_key_hold_ticks >= 20u || (now - s_fascia_key_press_ms) >= 2000u) {
            s_fascia_key_active = false;
            s_fascia_key_hold_ticks = 0;
            psa_source_arbiter_send_fascia_3e5(0x00, 0x00, 0x00, 0x00);
        }
    }

    if (s_arbiter.sync_state == SRC_SYNC_PHYSICAL_DEBOUNCE) {
        if ((now - s_arbiter.state_timer_ms) >= 800) {
            s_arbiter.reported_hu_source = s_arbiter.actual_rd4_source;
            s_arbiter.sync_state = SRC_SYNC_IDLE;
            psa_source_arbiter_push_state(s_arbiter.reported_hu_source, false);
            psa_source_arbiter_check_pending_station_list();
        }
    } else if (s_arbiter.sync_state == SRC_SYNC_WAIT_CONFIRM) {
        if ((now - s_arbiter.state_timer_ms) >= PSA_RD4_WAIT_CONFIRM_TIMEOUT_MS) {
            const vehicle_state_t *st = can_router_get_state();
            if (st == NULL || !st->media.radio.present) {
                psa_source_arbiter_abort_on_rd4_disconnect();
            } else if (s_arbiter.actual_rd4_source == 0) {
                s_arbiter.retry_count++;
                if (s_arbiter.retry_count >= PSA_RD4_MAX_SWITCH_RETRIES) {
                    psa_source_arbiter_abort_on_rd4_disconnect();
                    psa_source_arbiter_push_state(0, false);
                } else {
                    s_arbiter.state_timer_ms = now;
                }
            } else {
                s_arbiter.retry_count++;
                if (s_arbiter.retry_count >= PSA_RD4_MAX_SWITCH_RETRIES) {
                    s_arbiter.sync_state = SRC_SYNC_IDLE;
                    s_arbiter.reported_hu_source = s_arbiter.actual_rd4_source;
                    s_arbiter.target_source = 0;
                    psa_source_arbiter_push_state(s_arbiter.reported_hu_source, false);
                    psa_source_arbiter_check_pending_station_list();
                } else {
                    s_arbiter.last_pulse_source = s_arbiter.actual_rd4_source;
                    psa_source_arbiter_pulse_source();
                    s_arbiter.state_timer_ms = hal_get_tick_ms();
                }
            }
        }
    }

}

bool psa_source_arbiter_is_switching_in_progress(void) {
    return (s_arbiter.sync_state != SRC_SYNC_IDLE);
}

bool psa_source_arbiter_is_source_filtered(void) {
    if (s_arbiter.sync_state != SRC_SYNC_IDLE) {
        return true;
    }
    if (s_arbiter.reported_hu_source != 0 &&
        s_arbiter.actual_rd4_source != s_arbiter.reported_hu_source) {
        return true;
    }
    return false;
}

uint8_t psa_source_arbiter_get_target_source(void) {
    return s_arbiter.target_source;
}

uint8_t psa_source_arbiter_get_reported_source(void) {
    return s_arbiter.reported_hu_source;
}

bool psa_source_arbiter_is_target_source_reached(const struct vehicle_radio *radio) {
    if (s_arbiter.sync_state == SRC_SYNC_IDLE) {
        return true;
    }
    return psa_rd4_is_source(s_arbiter.target_source, (const vehicle_radio_t *)radio);
}


#endif /* CANBOX_HAS_PROFILE_PSA */
