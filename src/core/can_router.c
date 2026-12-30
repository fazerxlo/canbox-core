#include "core/can_router.h"
#include "core/canbox_config.h"
#include "core/can_sniffer.h"
#include "core/vehicle_profile.h"
#include "profiles/peugeot_407.h"
#include "profiles/psa_source_arbiter.h"
#include "protocols/hu_protocol.h"
#include "hal/hal_gpio.h"
#include "hal/hal_can.h"
#include <string.h>

typedef struct {
    bool     present;
    bool     sleep;
    uint8_t  source_mode;
    uint8_t  band;
    uint16_t freq_0_1mhz;
    uint8_t  preset_slot;
    uint8_t  indicators;
    uint8_t  power_status;
    char     station_name[9];
} router_radio_hdr_shadow_t;

typedef struct {
    vehicle_doors_t           doors;
    vehicle_wheel_t           wheel;
    vehicle_panel_key_t       panel_key;
    vehicle_climate_t         climate;
    vehicle_lights_t          lights;
    vehicle_tpms_t            tpms;
    vehicle_trip_t            trip;
    vehicle_radar_t           radar;
    vehicle_alert_item_t      realtime_alert;
    vehicle_audio_settings_t  audio;
    router_radio_hdr_shadow_t radio_hdr;
    vehicle_cdc_t             cdc;
    vehicle_config_t          config;
    vehicle_ignition_state_t  ignition_state;
    uint16_t                  speed_kmh;
    uint16_t                  rpm;
    int16_t                   steering_angle_deg;
    bool                      reverse_gear;
    uint8_t                   gear;
    int8_t                    coolant_temp_c;
    int8_t                    oil_temp_c;
    uint8_t                   fuel_liters;
    uint8_t                   fuel_percentage;
    bool                      fuel_low_warning;
    uint8_t                   oil_level_raw;
    uint16_t                  service_km;
    bool                      service_valid;
} router_sent_shadow_t;

static vehicle_state_t      s_current_state;
static router_sent_shadow_t s_last_sent_state;
static uint16_t        s_tpms_periodic_timer = 0;
static uint8_t         s_doors_periodic_timer = 0;
static uint8_t         s_telemetry_periodic_timer = 0;
static uint8_t         s_audio_sync_timer = 0;
static uint16_t        s_bulk_resync_timer = 0;
static bool            s_angle_reverse_synced = false;
static uint8_t         s_sas_reverse_timer = 0;
static uint16_t        s_media_resync_timer = 0;

static bool            s_initial_alerts_scanned = false;
static bool            s_bsi_alert_query_pending = false;
static uint8_t         s_bsi_alert_query_timeout_ticks = 0;
static uint16_t        s_prev_alert_ids[CANBOX_MAX_ACTIVE_ALERTS];
static uint8_t         s_prev_alert_count = 0;
#define CAN_SILENT_UNLOCK_VALID_FRAMES 2u
#define RD4_LIVENESS_TIMEOUT_TICKS     30u
#define SNIFFER_CAN_SILENCE_TICKS      50u
#define SNIFFER_UART_SILENCE_TICKS     150u

static uint16_t        s_can_inactivity_ticks = 0;
static bool            s_can_bus_sleeping = false;
static uint8_t         s_valid_can_rx_count = 0;
static uint8_t         s_rd4_inactivity_ticks = 0;
static uint8_t         s_sniffer_can_silence_ticks = 0;
static uint8_t         s_sniffer_uart_silence_ticks = 0;
static bool            s_sniffer_was_active = false;

static void router_copy_radio_hdr(router_radio_hdr_shadow_t *dst, const vehicle_radio_t *src) {
    dst->present      = src->present;
    dst->sleep        = src->sleep;
    dst->source_mode  = src->source_mode;
    dst->band         = src->band;
    dst->freq_0_1mhz  = src->freq_0_1mhz;
    dst->preset_slot  = src->preset_slot;
    dst->indicators   = src->indicators;
    dst->power_status = src->power_status;
    memcpy(dst->station_name, src->station_name, sizeof(dst->station_name));
}

static bool router_radio_hdr_changed(const router_radio_hdr_shadow_t *last, const vehicle_radio_t *cur) {
    return last->present != cur->present ||
           last->sleep != cur->sleep ||
           last->source_mode != cur->source_mode ||
           last->band != cur->band ||
           last->freq_0_1mhz != cur->freq_0_1mhz ||
           last->preset_slot != cur->preset_slot ||
           last->indicators != cur->indicators ||
           last->power_status != cur->power_status ||
           memcmp(last->station_name, cur->station_name, sizeof(last->station_name)) != 0;
}

static void router_sync_shadow_from_current(void) {
    s_last_sent_state.doors              = s_current_state.doors;
    s_last_sent_state.wheel              = s_current_state.wheel;
    s_last_sent_state.panel_key          = s_current_state.panel_key;
    s_last_sent_state.climate            = s_current_state.climate;
    s_last_sent_state.lights             = s_current_state.lights;
    s_last_sent_state.tpms               = s_current_state.tpms;
    s_last_sent_state.trip               = s_current_state.trip;
    s_last_sent_state.radar              = s_current_state.radar;
    s_last_sent_state.realtime_alert     = s_current_state.alerts.realtime_alert;
    s_last_sent_state.audio              = s_current_state.audio;
    router_copy_radio_hdr(&s_last_sent_state.radio_hdr, &s_current_state.media.radio);
    s_last_sent_state.cdc                = s_current_state.media.cdc;
    s_last_sent_state.config             = s_current_state.config;
    s_last_sent_state.ignition_state     = s_current_state.ignition_state;
    s_last_sent_state.speed_kmh          = s_current_state.speed_kmh;
    s_last_sent_state.rpm                = s_current_state.rpm;
    s_last_sent_state.steering_angle_deg = s_current_state.steering_angle_deg;
    s_last_sent_state.reverse_gear       = s_current_state.reverse_gear;
    s_last_sent_state.gear               = s_current_state.gear;
    s_last_sent_state.coolant_temp_c     = s_current_state.coolant_temp_c;
    s_last_sent_state.oil_temp_c         = s_current_state.oil_temp_c;
    s_last_sent_state.fuel_liters        = s_current_state.fuel_liters;
    s_last_sent_state.fuel_percentage    = s_current_state.fuel_percentage;
    s_last_sent_state.fuel_low_warning   = s_current_state.fuel_low_warning;
    s_last_sent_state.oil_level_raw      = s_current_state.oil_level_raw;
    s_last_sent_state.service_km         = s_current_state.service_km;
    s_last_sent_state.service_valid      = s_current_state.service_valid;
}

#if (CANBOX_PROFILE) == CANBOX_PROFILE_PSA_407 || defined(PLATFORM_LINUX)
/* 256-byte static Flash bitmask of all 44 CAN IDs in g_profile_psa.rules (including 6 MDF IDs) */
static const uint8_t s_psa_allowed_ids_bitmask[256] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x80, 0x02, 0x00, 0x40, 0x00,
    0x00, 0x08, 0x00, 0x00, 0x21, 0x21, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0xA2, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x2A, 0x20, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x80, 0xA3, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00,
    0x00, 0x10, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0xE2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x40, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};
#endif

#if defined(PLATFORM_LINUX)
bool can_router_psa_static_bitmask_contains(uint32_t can_id) {
    if (can_id > 0x7FF) {
        return false;
    }
    return (s_psa_allowed_ids_bitmask[can_id >> 3] & (uint8_t)(1U << (can_id & 7))) != 0;
}
#endif

#if (CANBOX_PROFILE) == CANBOX_PROFILE_PSA_407
void can_router_rebuild_filter(void) {
    /* Static Flash bitmask used in fixed PSA_407 build */
}

bool can_router_is_id_allowed(uint32_t can_id) {
    if (can_id > 0x7FF) {
        return false;
    }
    return (s_psa_allowed_ids_bitmask[can_id >> 3] & (uint8_t)(1U << (can_id & 7))) != 0;
}
#else
/* 256 bytes bitmask for 11-bit standard CAN IDs (0..2047): O(1) early rejection */
static uint8_t         s_allowed_ids_bitmask[256];

void can_router_rebuild_filter(void) {
    memset(s_allowed_ids_bitmask, 0, sizeof(s_allowed_ids_bitmask));
    const vehicle_profile_t *prof = vehicle_profile_get_active();
    if (!prof || !prof->rules) {
        return;
    }
    for (uint8_t i = 0; i < prof->rule_count; i++) {
        uint32_t id = prof->rules[i].can_id;
        if (id <= 0x7FF) {
            s_allowed_ids_bitmask[id >> 3] |= (uint8_t)(1U << (id & 7));
        }
    }
}

bool can_router_is_id_allowed(uint32_t can_id) {
    if (can_id > 0x7FF) {
        return false;
    }
    return (s_allowed_ids_bitmask[can_id >> 3] & (uint8_t)(1U << (can_id & 7))) != 0;
}
#endif

static void on_can_tx_sniffer_hook(const can_frame_t *frame) {
    if (can_sniffer_is_active()) {
        can_sniffer_on_can_frame(frame, true, hal_get_tick_ms());
    }
}

void can_router_init(void) {
    memset(&s_current_state, 0, sizeof(s_current_state));
    memset(&s_last_sent_state, 0, sizeof(s_last_sent_state));
    s_current_state.audio.master_volume = 15;
    s_current_state.audio.bass = 9;
    s_current_state.audio.treble = 9;
    s_current_state.audio.balance = 9;
    s_current_state.audio.fader = 9;
    s_current_state.audio.eq_preset = 0;
    s_current_state.audio.loudness = false;
    s_current_state.audio.speed_volume = false;
    s_current_state.audio.active_mode = 0;
    s_last_sent_state.audio = s_current_state.audio;
    s_current_state.coolant_temp_c = 0x7F;
    s_current_state.oil_temp_c = 0x7F;
    s_current_state.oil_level_raw = 0xFF;
    s_current_state.service_km = 0xFFFF;
    s_current_state.service_valid = false;
    s_last_sent_state.oil_level_raw = 0xFF;
    s_last_sent_state.service_km = 0xFFFF;
    s_last_sent_state.service_valid = false;
    s_current_state.fuel_liters = 0xFF;
    s_current_state.fuel_percentage = 0xFF;
    s_current_state.trip.instant_fuel_deci = 0xFFFF;
    s_last_sent_state.coolant_temp_c = 0x7F;
    s_last_sent_state.oil_temp_c = 0x7F;
    s_last_sent_state.fuel_liters = 0xFF;
    s_last_sent_state.fuel_percentage = 0xFF;
    s_last_sent_state.trip.instant_fuel_deci = 0xFFFF;
    s_tpms_periodic_timer = 0;
    s_doors_periodic_timer = 0;
    s_telemetry_periodic_timer = 0;
    s_audio_sync_timer = 0;
    s_bulk_resync_timer = 0;
    s_angle_reverse_synced = false;
    s_media_resync_timer = 0;
    s_initial_alerts_scanned = false;
    s_bsi_alert_query_pending = false;
    s_bsi_alert_query_timeout_ticks = 0;
    s_prev_alert_count = 0;
    memset(s_prev_alert_ids, 0, sizeof(s_prev_alert_ids));
    s_can_inactivity_ticks = 0;
    s_can_bus_sleeping = false;
    s_valid_can_rx_count = 0;
    s_rd4_inactivity_ticks = 0;
    s_sniffer_can_silence_ticks = 0;
    s_sniffer_uart_silence_ticks = 0;
    s_sniffer_was_active = false;
    s_current_state.media.radio.source_mode = 0xFF;
    memset(s_current_state.media.radio.station_name, ' ', 8);
    s_current_state.media.radio.station_name[8] = '\0';
    s_last_sent_state.radio_hdr.source_mode = 0xFF;
    memset(s_last_sent_state.radio_hdr.station_name, ' ', 8);
    s_last_sent_state.radio_hdr.station_name[8] = '\0';
    hal_gpio_write(GPIO_PIN_REVERSE_OUT, false);
    hal_gpio_write(GPIO_PIN_ILL_OUT, false);
    hal_gpio_write(GPIO_PIN_HEADUNIT_POWER, false);
    hal_gpio_write(GPIO_PIN_CAN_STBY, false);
    vehicle_profile_init();
    hu_protocol_init();
    psa_source_arbiter_init();
    can_sniffer_init();
    hal_can_set_tx_hook(on_can_tx_sniffer_hook);
    can_router_rebuild_filter();
}

static void can_router_flush_alert_journal(void) {
    if (!s_current_state.dirty.alert_journal) {
        return;
    }
    s_current_state.dirty.alert_journal = false;

    if (!s_initial_alerts_scanned) {
        /* Startup / first scan: transmit full summary table once; no popup toasts */
        s_initial_alerts_scanned = true;
        s_prev_alert_count = s_current_state.alerts.active_count;
        for (uint8_t i = 0; i < s_prev_alert_count && i < CANBOX_MAX_ACTIVE_ALERTS; i++) {
            s_prev_alert_ids[i] = s_current_state.alerts.active_items[i].can_alarm_id;
        }
        hu_protocol_send_alerts_summary(s_current_state.alerts.active_items, s_current_state.alerts.active_count);
        s_bsi_alert_query_pending = false;
    } else {
        bool has_new = false;
        bool has_cleared = false;

        /* Check for newly active alerts (0 -> 1 transition) */
        for (uint8_t i = 0; i < s_current_state.alerts.active_count; i++) {
            const vehicle_alert_item_t *item = &s_current_state.alerts.active_items[i];
            bool found = false;
            for (uint8_t j = 0; j < s_prev_alert_count; j++) {
                if (s_prev_alert_ids[j] == item->can_alarm_id) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                /* Edge-triggered new alert event (skip synthetic DPF which emits its own toast) */
                if (item->can_alarm_id != PSA_SYNTH_ALERT_DPF_ACTIVE) {
                    hu_protocol_send_alert_single(item);
                }
                has_new = true;
            }
        }

        /* Check for cleared alerts (1 -> 0 transition) */
        for (uint8_t i = 0; i < s_prev_alert_count; i++) {
            uint16_t prev_id = s_prev_alert_ids[i];
            bool found = false;
            for (uint8_t j = 0; j < s_current_state.alerts.active_count; j++) {
                if (s_current_state.alerts.active_items[j].can_alarm_id == prev_id) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                has_cleared = true;
            }
        }

        bool table_changed = has_new || has_cleared || (s_prev_alert_count != s_current_state.alerts.active_count);

        /* Transmit full summary table ONLY on table change or active query pending */
        if (table_changed || s_bsi_alert_query_pending) {
            hu_protocol_send_alerts_summary(s_current_state.alerts.active_items, s_current_state.alerts.active_count);
            s_bsi_alert_query_pending = false;
        }

        s_prev_alert_count = s_current_state.alerts.active_count;
        for (uint8_t i = 0; i < s_prev_alert_count && i < CANBOX_MAX_ACTIVE_ALERTS; i++) {
            s_prev_alert_ids[i] = s_current_state.alerts.active_items[i].can_alarm_id;
        }
    }
}

void can_router_process_can(const can_frame_t *frame) {
    if (!frame) return;

    // Wake transceiver and reset inactivity counter on any CAN activity
    if (s_can_bus_sleeping) {
        hal_gpio_write(GPIO_PIN_CAN_STBY, false);
        s_can_bus_sleeping = false;
    }
    s_can_inactivity_ticks = 0;
    s_sniffer_can_silence_ticks = 0;

    can_sniffer_on_can_frame(frame, false, hal_get_tick_ms());

    // Reject extended (29-bit), remote, malformed, or unmapped standard CAN IDs early (O(1) static bitmask)
    if (frame->is_extended || frame->is_remote || frame->dlc > CAN_MAX_DLC || !can_router_is_id_allowed(frame->id)) {
        return;
    }

    // Unlock hardware Silent Mode -> Normal Mode only after >= 2 valid profile-allowed standard frames
    if (hal_can_is_silent()) {
        if (s_valid_can_rx_count < CAN_SILENT_UNLOCK_VALID_FRAMES) {
            s_valid_can_rx_count++;
        }
        if (s_valid_can_rx_count >= CAN_SILENT_UNLOCK_VALID_FRAMES) {
            hal_can_set_silent(false);
        }
    }

    // Reset 3.0s RD4 0x165 liveness watchdog on valid non-zero 0x165 frames
    if (frame->id == PSA_CAN_ID_ETAT_AUTORADIO && frame->dlc >= 1u && frame->data[0] != 0x00u) {
        s_rd4_inactivity_ticks = 0;
    }

    vehicle_profile_process_frame(frame, &s_current_state);

    // During active CAN sniffing:
    // 1. Hold ACC status ON (GPIO_PIN_HEADUNIT_POWER = true)
    // 2. Do not change lighting (GPIO_PIN_ILL_OUT unchanged)
    // 3. Do not send any action commands or UI triggers to Head Unit
    if (can_sniffer_is_active()) {
        hal_gpio_write(GPIO_PIN_HEADUNIT_POWER, true);
        memset(&s_current_state.dirty, 0, sizeof(s_current_state.dirty));
        router_sync_shadow_from_current();
        return;
    }

    // Immediately push illumination hardware trigger on lighting change.
    // Strictly derive ILL from dash night illumination (0x036 B3[5]) so that
    // DRL (0x128 B4 headlights=1 in daylight with 0x036 B3[5]=0) does not
    // force the Head Unit into permanent dark mode.
    bool ill_active = s_current_state.lights.illumination;
    bool prev_ill   = s_last_sent_state.lights.illumination;
    if (ill_active != prev_ill) {
        hal_gpio_write(GPIO_PIN_ILL_OUT, ill_active);
    }
    s_last_sent_state.lights = s_current_state.lights;

    // Immediately push switched ACC / HU power on ignition transition
    // and reset ignition-cycle peak RPM / speed on transition to VEHICLE_IGNITION_ON
    bool acc_active = (s_current_state.ignition_state == VEHICLE_IGNITION_ON ||
                       s_current_state.ignition_state == VEHICLE_IGNITION_ACC);
    bool prev_acc   = (s_last_sent_state.ignition_state == VEHICLE_IGNITION_ON ||
                       s_last_sent_state.ignition_state == VEHICLE_IGNITION_ACC);
    if (s_current_state.ignition_state != s_last_sent_state.ignition_state) {
        if (s_current_state.ignition_state == VEHICLE_IGNITION_ON) {
            s_current_state.rpm = 0;
            s_current_state.speed_kmh = 0;
            s_current_state.dirty.telemetry = true;
        }
        if (acc_active != prev_acc) {
            hal_gpio_write(GPIO_PIN_HEADUNIT_POWER, acc_active);
        }
        s_last_sent_state.ignition_state = s_current_state.ignition_state;
    }

    // Immediately push reverse hardware trigger on reverse gear change (zero latency)
    if (s_current_state.reverse_gear != s_last_sent_state.reverse_gear) {
        hal_gpio_write(GPIO_PIN_REVERSE_OUT, s_current_state.reverse_gear);
        hu_protocol_send_reverse(s_current_state.reverse_gear);
        s_last_sent_state.reverse_gear = s_current_state.reverse_gear;
    }

    // Immediately push high-priority event-driven changes (steering keys)
    if (s_current_state.wheel.active_key != s_last_sent_state.wheel.active_key ||
        s_current_state.wheel.press_state != s_last_sent_state.wheel.press_state) {
        
        /* Only emit if either current or previous state had an active key */
        if (s_current_state.wheel.active_key != WHEEL_KEY_NONE ||
            s_last_sent_state.wheel.active_key != WHEEL_KEY_NONE) {
            hu_protocol_send_wheel_key(&s_current_state.wheel);
            s_last_sent_state.wheel = s_current_state.wheel;

            /* If this was a momentary pulse key (rotary scroll), emit immediate release */
            if (s_current_state.wheel.press_state != 0 &&
                (s_current_state.wheel.active_key == WHEEL_KEY_SCROLL_UP ||
                 s_current_state.wheel.active_key == WHEEL_KEY_SCROLL_DOWN)) {
                s_current_state.wheel.active_key = WHEEL_KEY_NONE;
                s_current_state.wheel.press_state = 0;
                hu_protocol_send_wheel_key(&s_current_state.wheel);
                s_last_sent_state.wheel = s_current_state.wheel;
            }
        } else {
            s_last_sent_state.wheel = s_current_state.wheel;
        }
    }

    // Immediately push panel/fascia key events on change
    if (s_current_state.panel_key.key_code != s_last_sent_state.panel_key.key_code ||
        s_current_state.panel_key.press_state != s_last_sent_state.panel_key.press_state) {

        hu_protocol_send_panel_key(&s_current_state.panel_key);
        s_last_sent_state.panel_key = s_current_state.panel_key;
    }

    // Immediately push door status updates on change
    if (s_current_state.dirty.doors || memcmp(&s_current_state.doors, &s_last_sent_state.doors, sizeof(vehicle_doors_t)) != 0) {
        s_current_state.dirty.doors = false;
        hu_protocol_send_doors(&s_current_state.doors);
        s_last_sent_state.doors = s_current_state.doors;
    }

    // Immediately push climate updates on change
    if (s_current_state.dirty.climate || memcmp(&s_current_state.climate, &s_last_sent_state.climate, sizeof(vehicle_climate_t)) != 0) {
        s_current_state.dirty.climate = false;
        hu_protocol_send_climate(&s_current_state.climate);
        s_last_sent_state.climate = s_current_state.climate;
    }

    // Immediately push TPMS updates on change (decoupling numeric pressures and discrete alarms)
    if (s_current_state.tpms.valid) {
        bool first_tpms = !s_last_sent_state.tpms.valid;
        bool pressures_changed = first_tpms || (memcmp(s_current_state.tpms.pressure_bar_deci,
                                                       s_last_sent_state.tpms.pressure_bar_deci,
                                                       sizeof(s_current_state.tpms.pressure_bar_deci)) != 0);
        bool alarms_changed = first_tpms || (memcmp(s_current_state.tpms.alarm_state,
                                                    s_last_sent_state.tpms.alarm_state,
                                                    sizeof(s_current_state.tpms.alarm_state)) != 0);

        if (pressures_changed && alarms_changed) {
            hu_protocol_send_tpms(&s_current_state.tpms);
            s_last_sent_state.tpms = s_current_state.tpms;
        } else if (pressures_changed) {
            hu_protocol_send_tpms_numeric(&s_current_state.tpms);
            memcpy(s_last_sent_state.tpms.pressure_bar_deci,
                   s_current_state.tpms.pressure_bar_deci,
                   sizeof(s_current_state.tpms.pressure_bar_deci));
            s_last_sent_state.tpms.valid = true;
        } else if (alarms_changed) {
            hu_protocol_send_tpms_discrete(&s_current_state.tpms);
            memcpy(s_last_sent_state.tpms.alarm_state,
                   s_current_state.tpms.alarm_state,
                   sizeof(s_current_state.tpms.alarm_state));
            s_last_sent_state.tpms.valid = true;
        }
    }

    // Immediately push trip computer updates on new valid trip frames
    if (s_current_state.dirty.trip_page != 0) {
        uint8_t page = s_current_state.dirty.trip_page;
        s_current_state.dirty.trip_page = 0;
        if (page == 1 && s_current_state.trip.instant_valid) {
            if (!s_last_sent_state.trip.instant_valid ||
                s_current_state.trip.instant_fuel_deci != s_last_sent_state.trip.instant_fuel_deci ||
                s_current_state.trip.range_km != s_last_sent_state.trip.range_km ||
                s_current_state.trip.dest_dist_km != s_last_sent_state.trip.dest_dist_km) {
                hu_protocol_send_trip_instant(&s_current_state.trip);
                s_last_sent_state.trip.instant_fuel_deci = s_current_state.trip.instant_fuel_deci;
                s_last_sent_state.trip.range_km = s_current_state.trip.range_km;
                s_last_sent_state.trip.dest_dist_km = s_current_state.trip.dest_dist_km;
                s_last_sent_state.trip.instant_valid = true;
            }
        } else if (page == 2 && s_current_state.trip.trip1_valid) {
            if (!s_last_sent_state.trip.trip1_valid ||
                s_current_state.trip.trip1_avg_fuel != s_last_sent_state.trip.trip1_avg_fuel ||
                s_current_state.trip.trip1_avg_speed != s_last_sent_state.trip.trip1_avg_speed ||
                s_current_state.trip.trip1_distance_km != s_last_sent_state.trip.trip1_distance_km) {
                hu_protocol_send_trip1(&s_current_state.trip);
                s_last_sent_state.trip.trip1_avg_fuel = s_current_state.trip.trip1_avg_fuel;
                s_last_sent_state.trip.trip1_avg_speed = s_current_state.trip.trip1_avg_speed;
                s_last_sent_state.trip.trip1_distance_km = s_current_state.trip.trip1_distance_km;
                s_last_sent_state.trip.trip1_valid = true;
            }
        } else if (page == 3 && s_current_state.trip.trip2_valid) {
            if (!s_last_sent_state.trip.trip2_valid ||
                s_current_state.trip.trip2_avg_fuel != s_last_sent_state.trip.trip2_avg_fuel ||
                s_current_state.trip.trip2_avg_speed != s_last_sent_state.trip.trip2_avg_speed ||
                s_current_state.trip.trip2_distance_km != s_last_sent_state.trip.trip2_distance_km) {
                hu_protocol_send_trip2(&s_current_state.trip);
                s_last_sent_state.trip.trip2_avg_fuel = s_current_state.trip.trip2_avg_fuel;
                s_last_sent_state.trip.trip2_avg_speed = s_current_state.trip.trip2_avg_speed;
                s_last_sent_state.trip.trip2_distance_km = s_current_state.trip.trip2_distance_km;
                s_last_sent_state.trip.trip2_valid = true;
            }
        }
    }

    // Powertrain & fluid telemetry (Cmd 0x1A/0xEB) is strictly rate-limited to max 1 Hz
    // in can_router_periodic_100ms() regardless of RPM/speed delta to prevent UART flooding.
    if (s_current_state.dirty.telemetry) {
        s_current_state.dirty.telemetry = false;
    }

    // Immediately push reverse status updates (pull physical BACK wire + notify HU protocol)
    if (s_current_state.reverse_gear != s_last_sent_state.reverse_gear) {
        hal_gpio_write(GPIO_PIN_REVERSE_OUT, s_current_state.reverse_gear);
        hu_protocol_send_reverse(s_current_state.reverse_gear);
        s_last_sent_state.reverse_gear = s_current_state.reverse_gear;
    }

    // Push dynamic trajectory steering angle on change, only while reverse gear is engaged
    if (s_current_state.reverse_gear) {
        if (s_current_state.steering_angle_deg != s_last_sent_state.steering_angle_deg ||
            !s_angle_reverse_synced) {
            hu_protocol_send_steering_angle(s_current_state.steering_angle_deg);
            s_last_sent_state.steering_angle_deg = s_current_state.steering_angle_deg;
            s_angle_reverse_synced = true;
        }
    } else {
        s_angle_reverse_synced = false;
    }

    // Immediately push radar telemetry on updates
    if (s_current_state.dirty.radar) {
        s_current_state.dirty.radar = false;
        if (memcmp(&s_current_state.radar, &s_last_sent_state.radar, sizeof(vehicle_radar_t)) != 0) {
            hu_protocol_send_radar(&s_current_state.radar);
            s_last_sent_state.radar = s_current_state.radar;
        }
    }

    // Immediately push single alert popup or clear
    if (s_current_state.dirty.alert_realtime) {
        s_current_state.dirty.alert_realtime = false;
        if (s_current_state.alerts.realtime_alert.is_active) {
            if (!s_last_sent_state.realtime_alert.is_active ||
                s_current_state.alerts.realtime_alert.can_alarm_id != s_last_sent_state.realtime_alert.can_alarm_id ||
                s_current_state.alerts.realtime_alert.door_mask != s_last_sent_state.realtime_alert.door_mask ||
                s_current_state.alerts.realtime_alert.param_detail != s_last_sent_state.realtime_alert.param_detail) {
                hu_protocol_send_alert_single(&s_current_state.alerts.realtime_alert);
            }
            s_last_sent_state.realtime_alert = s_current_state.alerts.realtime_alert;
        } else if (s_last_sent_state.realtime_alert.is_active) {
            /* Alert was previously active and is now cleared: send dismissal single frame */
            vehicle_alert_item_t dismiss_alert = s_last_sent_state.realtime_alert;
            dismiss_alert.is_active = false;
            dismiss_alert.display_req = false;
            hu_protocol_send_alert_single(&dismiss_alert);

            s_last_sent_state.realtime_alert = s_current_state.alerts.realtime_alert;
            hu_protocol_send_alerts_summary(s_current_state.alerts.active_items, s_current_state.alerts.active_count);
        }
    }

    // Handle alert journal updates (edge-triggered single alerts & table synchronization)
    can_router_flush_alert_journal();

    // Immediately push audio settings updates on change
    if (s_current_state.dirty.audio) {
        s_current_state.dirty.audio = false;
        if (memcmp(&s_current_state.audio, &s_last_sent_state.audio, sizeof(vehicle_audio_settings_t)) != 0) {
            hu_protocol_send_audio_settings(&s_current_state.audio);
            s_last_sent_state.audio = s_current_state.audio;
        }
    }

    // Immediately push car configuration / personalization updates on change
    // Gate on active_profile_id != 0 so early 0x036 cluster_dimmer updates before first 0x260
    // never emit all-zero 0x76/0x79 frames that flicker HU toggles OFF.
    if (s_current_state.dirty.config) {
        s_current_state.dirty.config = false;
        if (s_current_state.config.active_profile_id != 0 &&
            memcmp(&s_current_state.config, &s_last_sent_state.config, sizeof(vehicle_config_t)) != 0) {
            hu_protocol_send_central_state1(&s_current_state.config);
            hu_protocol_send_central_state2(&s_current_state.config, &s_current_state);
            s_last_sent_state.config = s_current_state.config;
        }
    }

    // Immediately push radio tuner & source updates on change
    if (s_current_state.dirty.radio) {
        s_current_state.dirty.radio = false;

        bool radio_changed = false;
        if (s_current_state.media.radio.source_mode >= 0x20) {
            /* External sources (AUX, CD, CDC) or OFF (0xFF):
             * Only present (first 0x165 arrival), source_mode, or power_status changes trigger 0x84.
             * Background tuner changes (0x225/0x2A5) are cached without emitting 0x84. */
            if (s_current_state.media.radio.present != s_last_sent_state.radio_hdr.present ||
                s_current_state.media.radio.source_mode != s_last_sent_state.radio_hdr.source_mode ||
                s_current_state.media.radio.power_status != s_last_sent_state.radio_hdr.power_status) {
                radio_changed = true;
            }
        } else {
            /* Radio tuner mode (< 0x20): any change in frequency, band, preset, indicators, name, power, or source */
            if (router_radio_hdr_changed(&s_last_sent_state.radio_hdr, &s_current_state.media.radio)) {
                radio_changed = true;
            }
        }

        if (radio_changed) {
            if (psa_source_arbiter_is_source_filtered() || s_current_state.media.radio.power_status == 3) {
                /* Suppress intermediate 0x84 broadcast while RD4 source switch, debounce, or mute/transition is in progress */
            } else {
                uint8_t old_src = s_last_sent_state.radio_hdr.source_mode;
                uint8_t new_src = s_current_state.media.radio.source_mode;

                /* If transitioning away from CD/CDC (0x20/0x30/0x31), notify HU that CD playback has stopped */
                bool old_is_cd = (old_src == 0x20 || old_src == 0x30 || old_src == 0x31);
                bool new_is_cd = (new_src == 0x20 || new_src == 0x30 || new_src == 0x31);
                if (old_is_cd && !new_is_cd) {
                    s_current_state.media.cdc.play_status = 0x01; /* Pause/Stop */
                    hu_protocol_send_media_state(&s_current_state.media.cdc);
                    s_last_sent_state.cdc = s_current_state.media.cdc;
                }

                hu_protocol_send_radio_state(&s_current_state.media.radio);

                /* If transitioning to radio mode, also refresh presets and radio text */
                if (old_src >= 0x20 && new_src < 0x20) {
                    hu_protocol_send_radio_presets(&s_current_state.media.radio);
                    s_current_state.dirty.radio_preset = false;
                    if (s_current_state.media.radio.radio_text_len > 0) {
                        hu_protocol_send_radio_text(s_current_state.media.radio.radio_text, s_current_state.media.radio.radio_text_len);
                        s_current_state.dirty.radio_text = false;
                    }
                } else if (!old_is_cd && new_is_cd) {
                    hu_protocol_send_media_state(&s_current_state.media.cdc);
                    s_last_sent_state.cdc = s_current_state.media.cdc;
                    if (s_current_state.media.cd_text.valid) {
                        hu_protocol_send_cd_text(&s_current_state.media.cd_text);
                    }
                }

                router_copy_radio_hdr(&s_last_sent_state.radio_hdr, &s_current_state.media.radio);
            }
        } else if (s_current_state.media.radio.source_mode >= 0x20) {
            /* Keep cached radio state aligned without sending serial frames */
            router_copy_radio_hdr(&s_last_sent_state.radio_hdr, &s_current_state.media.radio);
        }
    }

    // Immediately push radio preset list updates on change (only if currently in radio tuner mode)
    if (s_current_state.dirty.radio_preset) {
        s_current_state.dirty.radio_preset = false;
        if (!psa_source_arbiter_is_source_filtered() &&
            s_current_state.media.radio.source_mode < 0x20 && s_current_state.media.radio.power_status != 0) {
            hu_protocol_send_radio_presets(&s_current_state.media.radio);
        }
    }

    // Immediately push dynamic RDS RadioText on change (only if currently in radio tuner mode)
    if (s_current_state.dirty.radio_text) {
        s_current_state.dirty.radio_text = false;
        if (!psa_source_arbiter_is_source_filtered() &&
            s_current_state.media.radio.source_mode < 0x20 && s_current_state.media.radio.power_status != 0) {
            hu_protocol_send_radio_text(s_current_state.media.radio.radio_text, s_current_state.media.radio.radio_text_len);
        }
    }

    // Immediately push CD / CD Changer (CDC) updates on change (only when in CD mode)
    if (s_current_state.dirty.cdc) {
        s_current_state.dirty.cdc = false;
        uint8_t src = s_current_state.media.radio.source_mode;
        bool is_cd_source = (src == 0x20 || src == 0x30 || src == 0x31 ||
                             (!s_current_state.media.radio.present && s_current_state.media.cdc.active_disc != 0));
        if (is_cd_source && memcmp(&s_current_state.media.cdc, &s_last_sent_state.cdc, sizeof(vehicle_cdc_t)) != 0) {
            if (psa_source_arbiter_is_source_filtered()) {
                /* Suppress intermediate 0x97 broadcast while RD4 source switch or debounce is in progress */
            } else {
                hu_protocol_send_media_state(&s_current_state.media.cdc);
                s_last_sent_state.cdc = s_current_state.media.cdc;
            }
        }
    }

    // Immediately push active track CD-Text (Cmd 0x98) on change (only when in CD mode)
    if (s_current_state.dirty.cd_text) {
        s_current_state.dirty.cd_text = false;
        uint8_t src = s_current_state.media.radio.source_mode;
        bool is_cd_source = (src == 0x20 || src == 0x30 || src == 0x31 || !s_current_state.media.radio.present);
        if (is_cd_source && s_current_state.media.cd_text.valid &&
            !psa_source_arbiter_is_source_filtered()) {
            hu_protocol_send_cd_text(&s_current_state.media.cd_text);
        }
    }

    // Immediately push 4-track CD LIST window (Cmd 0x99) on change (only when in CD mode)
    if (s_current_state.dirty.cd_list) {
        s_current_state.dirty.cd_list = false;
        uint8_t src = s_current_state.media.radio.source_mode;
        bool is_cd_source = (src == 0x20 || src == 0x30 || src == 0x31 || !s_current_state.media.radio.present);
        if (is_cd_source && s_current_state.media.cd_list.valid &&
            !psa_source_arbiter_is_source_filtered()) {
            hu_protocol_send_cd_list(&s_current_state.media.cd_list);
        }
    }
}

void can_router_push_radio_and_media_state(void) {
    if (!s_current_state.media.radio.present) {
        if (psa_source_arbiter_get_reported_source() == PSA_RD4_SRC_AUX) {
            vehicle_radio_t aux_radio;
            memset(&aux_radio, 0, sizeof(aux_radio));
            aux_radio.source_mode = 0x40;
            aux_radio.power_status = 0x01;
            hu_protocol_send_radio_state(&aux_radio);
            return;
        }
    }

    uint8_t old_src = s_last_sent_state.radio_hdr.source_mode;
    uint8_t new_src = s_current_state.media.radio.source_mode;

    /* If transitioning away from CD/CDC (0x20/0x30/0x31), notify HU that CD playback has stopped */
    bool old_is_cd = (old_src == 0x20 || old_src == 0x30 || old_src == 0x31);
    bool new_is_cd = (new_src == 0x20 || new_src == 0x30 || new_src == 0x31);
    if (old_is_cd && !new_is_cd) {
        s_current_state.media.cdc.play_status = 0x01; /* Pause/Stop */
        hu_protocol_send_media_state(&s_current_state.media.cdc);
        s_last_sent_state.cdc = s_current_state.media.cdc;
    }

    hu_protocol_send_radio_state(&s_current_state.media.radio);
    router_copy_radio_hdr(&s_last_sent_state.radio_hdr, &s_current_state.media.radio);

    if (s_current_state.media.radio.source_mode < 0x20 && s_current_state.media.radio.power_status != 0) {
        hu_protocol_send_radio_presets(&s_current_state.media.radio);
        s_current_state.dirty.radio_preset = false;
        if (s_current_state.media.radio.radio_text_len > 0) {
            hu_protocol_send_radio_text(s_current_state.media.radio.radio_text, s_current_state.media.radio.radio_text_len);
            s_current_state.dirty.radio_text = false;
        }
    } else if (s_current_state.media.radio.source_mode == 0x20 ||
               s_current_state.media.radio.source_mode == 0x30 ||
               s_current_state.media.radio.source_mode == 0x31) {
        hu_protocol_send_media_state(&s_current_state.media.cdc);
        s_last_sent_state.cdc = s_current_state.media.cdc;
        if (s_current_state.media.cd_text.valid) {
            hu_protocol_send_cd_text(&s_current_state.media.cd_text);
        }
    }
}

void can_router_trigger_full_state_push(void) {
    s_current_state.dirty.radio = true;
    s_current_state.dirty.radio_preset = true;
    s_current_state.dirty.radio_text = true;
    s_current_state.dirty.audio = true;
    s_current_state.dirty.doors = true;
    s_current_state.dirty.climate = true;
    s_current_state.dirty.config = true;

    can_router_push_radio_and_media_state();
    s_current_state.dirty.radio = false;

    hu_protocol_send_doors(&s_current_state.doors);
    s_last_sent_state.doors = s_current_state.doors;
    s_current_state.dirty.doors = false;

    hu_protocol_send_climate(&s_current_state.climate);
    s_last_sent_state.climate = s_current_state.climate;
    s_current_state.dirty.climate = false;

    hu_protocol_send_central_state1(&s_current_state.config);
    hu_protocol_send_central_state2(&s_current_state.config, &s_current_state);
    s_last_sent_state.config = s_current_state.config;
    s_current_state.dirty.config = false;

    if (s_current_state.audio.valid) {
        vehicle_audio_settings_t sync_audio = s_current_state.audio;
        sync_audio.active_mode = 0;
        hu_protocol_send_audio_settings(&sync_audio);
        s_last_sent_state.audio = sync_audio;
        s_current_state.dirty.audio = false;
    }

    hu_protocol_send_telemetry_state(&s_current_state);
    s_last_sent_state.speed_kmh = s_current_state.speed_kmh;
    s_last_sent_state.rpm = s_current_state.rpm;
    s_last_sent_state.coolant_temp_c = s_current_state.coolant_temp_c;
    s_last_sent_state.oil_temp_c = s_current_state.oil_temp_c;
    s_last_sent_state.oil_level_raw = s_current_state.oil_level_raw;
    s_last_sent_state.service_km = s_current_state.service_km;
    s_last_sent_state.service_valid = s_current_state.service_valid;
    s_last_sent_state.fuel_liters = s_current_state.fuel_liters;
    s_last_sent_state.fuel_percentage = s_current_state.fuel_percentage;
    s_last_sent_state.fuel_low_warning = s_current_state.fuel_low_warning;
    s_last_sent_state.gear = s_current_state.gear;
    s_last_sent_state.trip.instant_fuel_deci = s_current_state.trip.instant_fuel_deci;
    s_telemetry_periodic_timer = 0;

    hu_protocol_send_trip_instant(&s_current_state.trip);
    hu_protocol_send_trip1(&s_current_state.trip);
    hu_protocol_send_trip2(&s_current_state.trip);
    hu_protocol_send_radar(&s_current_state.radar);
    hu_protocol_send_tpms(&s_current_state.tpms);
    hu_protocol_send_alerts_summary(s_current_state.alerts.active_items, s_current_state.alerts.active_count);

    s_bulk_resync_timer = 0;
    s_media_resync_timer = 0;
}

void can_router_push_central_settings(void) {
    hu_protocol_send_central_state1(&s_current_state.config);
    hu_protocol_send_central_state2(&s_current_state.config, &s_current_state);
}

void can_router_push_climate_doors_dsp(void) {
    hu_protocol_send_climate(&s_current_state.climate);
    hu_protocol_send_doors(&s_current_state.doors);
    if (s_current_state.audio.valid) {
        vehicle_audio_settings_t sync_audio = s_current_state.audio;
        sync_audio.active_mode = 0;
        hu_protocol_send_audio_settings(&sync_audio);
    }
}

void can_router_push_media_header(void) {
    if (!psa_source_arbiter_is_source_filtered()) {
        hu_protocol_send_radio_state(&s_current_state.media.radio);
        if (s_current_state.media.radio.source_mode == 0x20 ||
            s_current_state.media.radio.source_mode == 0x30 ||
            s_current_state.media.radio.source_mode == 0x31) {
            hu_protocol_send_media_state(&s_current_state.media.cdc);
            if (s_current_state.media.cd_text.valid) {
                hu_protocol_send_cd_text(&s_current_state.media.cd_text);
            }
        }
    }
}

void can_router_process_uart_byte(uint8_t byte) {
    s_sniffer_uart_silence_ticks = 0;
    hu_protocol_feed_byte(byte);
}

void can_router_periodic_100ms(void) {
    // While Sniffer Mode is active:
    // 1. Auto-stop sniffer if vehicle CAN is silent >= 5.0s OR HU UART is silent >= 15.0s
    // 2. Hold ACC status ON (GPIO_PIN_HEADUNIT_POWER = true) while actively sniffing
    // 3. Suppress non-essential background action and resync bursts
    if (can_sniffer_is_active()) {
        if (!s_sniffer_was_active) {
            s_sniffer_was_active = true;
            s_sniffer_can_silence_ticks = 0;
            s_sniffer_uart_silence_ticks = 0;
        }
        if (s_sniffer_can_silence_ticks < 255u) {
            s_sniffer_can_silence_ticks++;
        }
        if (s_sniffer_uart_silence_ticks < 255u) {
            s_sniffer_uart_silence_ticks++;
        }
        if (s_sniffer_can_silence_ticks >= SNIFFER_CAN_SILENCE_TICKS ||
            s_sniffer_uart_silence_ticks >= SNIFFER_UART_SILENCE_TICKS) {
            bool can_was_silent = (s_sniffer_can_silence_ticks >= SNIFFER_CAN_SILENCE_TICKS);
            can_sniffer_abort(hal_get_tick_ms());
            if (can_was_silent) {
                s_can_inactivity_ticks = 29u; /* Immediately trigger safe bus sleep below */
            }
        } else {
            s_can_inactivity_ticks = 0;
            hal_gpio_write(GPIO_PIN_HEADUNIT_POWER, true);
            hu_protocol_send_heartbeat();
            return;
        }
    }

    if (s_sniffer_was_active) {
        s_sniffer_was_active = false;
        bool acc_active = (s_current_state.ignition_state == VEHICLE_IGNITION_ON ||
                           s_current_state.ignition_state == VEHICLE_IGNITION_ACC);
        hal_gpio_write(GPIO_PIN_HEADUNIT_POWER, acc_active);
        s_last_sent_state.ignition_state = s_current_state.ignition_state;
    }

    // Bus Inactivity & Safe Sleep Watchdog (3.0s / 30 ticks of total CAN silence)
    if (++s_can_inactivity_ticks >= 30) {
        s_can_inactivity_ticks = 30; /* Clamp */
        if (!s_can_bus_sleeping) {
            s_current_state.ignition_on = false;
            s_current_state.media.radio.present = false;
            s_current_state.media.radio.power_status = 0x00;
            s_current_state.media.radio.source_mode = 0xFF;
            s_current_state.media.radio.sleep = false;
            s_current_state.economy_mode = false;
            s_current_state.ignition_state = VEHICLE_IGNITION_OFF;
            s_last_sent_state.ignition_state = VEHICLE_IGNITION_OFF;
            {
                const vehicle_profile_t *prof = vehicle_profile_get_active();
                if (prof && prof->on_bus_sleep) {
                    prof->on_bus_sleep();
                }
            }
            hal_gpio_write(GPIO_PIN_HEADUNIT_POWER, false);
            hal_gpio_write(GPIO_PIN_ILL_OUT, false);
            hal_gpio_write(GPIO_PIN_REVERSE_OUT, false);
            hal_gpio_write(GPIO_PIN_CAN_STBY, true); /* Silent/Standby mode */
            s_valid_can_rx_count = 0;
            s_rd4_inactivity_ticks = 0;
            hal_can_set_silent(true);
            s_audio_sync_timer = 0;
            s_can_bus_sleeping = true;
        }
    }

    // When bus is sleeping, halt all periodic transmissions and heartbeats
    if (s_can_bus_sleeping) {
        return;
    }

    // RD4 3.0s (30 x 100ms) 0x165 liveness watchdog while CAN bus is awake
    if (s_current_state.media.radio.present) {
        if (++s_rd4_inactivity_ticks >= RD4_LIVENESS_TIMEOUT_TICKS) {
            s_rd4_inactivity_ticks = 0;
            s_current_state.media.radio.present = false;
            s_current_state.media.radio.power_status = 0x00;
            s_current_state.media.radio.source_mode = 0xFF;
            s_current_state.media.radio.sleep = false;
            psa_on_rd4_disconnect(&s_current_state);
            psa_rd4_reset_isotp();
            psa_source_arbiter_abort_on_rd4_disconnect();

            bool acc_active = (s_current_state.ignition_state == VEHICLE_IGNITION_ON ||
                               s_current_state.ignition_state == VEHICLE_IGNITION_ACC);
            bool prev_acc   = (s_last_sent_state.ignition_state == VEHICLE_IGNITION_ON ||
                               s_last_sent_state.ignition_state == VEHICLE_IGNITION_ACC);
            if (acc_active != prev_acc) {
                hal_gpio_write(GPIO_PIN_HEADUNIT_POWER, acc_active);
                s_last_sent_state.ignition_state = s_current_state.ignition_state;
            }

            if (!can_sniffer_is_active()) {
                hu_protocol_send_radio_state(&s_current_state.media.radio);
                router_copy_radio_hdr(&s_last_sent_state.radio_hdr, &s_current_state.media.radio);
            }
        }
    } else {
        s_rd4_inactivity_ticks = 0;
    }

    // Re-emit SAS (Cmd 0x11) every 300 ms while reverse is engaged so the camera
    // Activity (opened after the first frame) receives the angle without a wheel turn.
    if (s_current_state.reverse_gear) {
        if (++s_sas_reverse_timer >= 3) {
            s_sas_reverse_timer = 0;
            hu_protocol_send_steering_angle(s_current_state.steering_angle_deg);
            s_last_sent_state.steering_angle_deg = s_current_state.steering_angle_deg;
        }
    } else {
        s_sas_reverse_timer = 0;
    }

    // Periodic RD4 Source Arbiter tick (100ms)
    psa_source_arbiter_tick_100ms();

    // Periodic PSA car config / virtual MDF tick (100ms)
    psa_car_config_periodic_100ms();

    // Periodic PSA DPF (FAP) active regeneration detector tick (100ms)
    {
        const vehicle_profile_t *prof = vehicle_profile_get_active();
        if (prof && prof->id == VEHICLE_PROFILE_PSA_2004) {
            psa_dpf_periodic_100ms(&s_current_state);
            can_router_flush_alert_journal();
        }
    }

    // Broadcast periodic powertrain & fluid telemetry (Cmd 0x1A/0xEB) at 1 Hz (1000ms) keepalive while ignition is ON
    if (!can_sniffer_is_active() && s_current_state.ignition_on) {
        if (++s_telemetry_periodic_timer >= 10) {
            s_telemetry_periodic_timer = 0;
            hu_protocol_send_telemetry_state(&s_current_state);
            s_last_sent_state.speed_kmh = s_current_state.speed_kmh;
            s_last_sent_state.rpm = s_current_state.rpm;
            s_last_sent_state.coolant_temp_c = s_current_state.coolant_temp_c;
            s_last_sent_state.oil_temp_c = s_current_state.oil_temp_c;
            s_last_sent_state.oil_level_raw = s_current_state.oil_level_raw;
            s_last_sent_state.service_km = s_current_state.service_km;
            s_last_sent_state.service_valid = s_current_state.service_valid;
            s_last_sent_state.fuel_liters = s_current_state.fuel_liters;
            s_last_sent_state.fuel_percentage = s_current_state.fuel_percentage;
            s_last_sent_state.fuel_low_warning = s_current_state.fuel_low_warning;
            s_last_sent_state.gear = s_current_state.gear;
            s_last_sent_state.trip.instant_fuel_deci = s_current_state.trip.instant_fuel_deci;
        }
    } else {
        s_telemetry_periodic_timer = 0;
    }

    // Broadcast periodic states (Vehicle speed, RPM)
    if (!can_sniffer_is_active() &&
        (s_current_state.speed_kmh != s_last_sent_state.speed_kmh ||
         s_current_state.rpm != s_last_sent_state.rpm)) {

        hu_protocol_send_telemetry(s_current_state.speed_kmh,
                                   s_current_state.rpm,
                                   0);

        s_last_sent_state.speed_kmh = s_current_state.speed_kmh;
        s_last_sent_state.rpm = s_current_state.rpm;
    }

    // Repeat door status frame at 1 Hz (every 1000ms / 10 ticks) while ANY door/trunk/hood is open.
    // Stops repeating as soon as all doors are closed.
    bool any_door_open = s_current_state.doors.door_driver ||
                         s_current_state.doors.door_passenger ||
                         s_current_state.doors.door_rear_left ||
                         s_current_state.doors.door_rear_right ||
                         s_current_state.doors.trunk ||
                         s_current_state.doors.hood;

    if (any_door_open) {
        if (++s_doors_periodic_timer >= 10) {
            s_doors_periodic_timer = 0;
            if (!can_sniffer_is_active()) {
                hu_protocol_send_doors(&s_current_state.doors);
            }
        }
    } else {
        s_doors_periodic_timer = 0;
    }

    // Periodically refresh TPMS telemetry every 30 seconds (300 * 100ms ticks)
    if (++s_tpms_periodic_timer >= 300) {
        s_tpms_periodic_timer = 0;
        if (!can_sniffer_is_active() && s_current_state.tpms.valid) {
            hu_protocol_send_tpms(&s_current_state.tpms);
        }
    }

    // Periodic audio settings transmission:
    // While inside an active DSP menu (active_mode >= 2), transmit every 1000ms (10 ticks)
    // with the current active mode so the Head Unit display stays active and refreshed.
    // When no menu is open (active_mode == 0), suppress 1 Hz periodic transmission to prevent
    // unnecessary serial traffic (passive sync is handled via 60s bulk resync).
    if (s_current_state.audio.valid) {
        if (s_current_state.audio.active_mode >= 2) {
            if (++s_audio_sync_timer >= 10) {
                s_audio_sync_timer = 0;
                hu_protocol_send_audio_settings(&s_current_state.audio);
            }
        } else {
            s_audio_sync_timer = 0;
        }
    }

    // Periodic bulk state resync at 60 seconds (600 * 100ms = 60s)
    // Ensures Android Head Unit recovers state after a silent reboot or app restart
    if (++s_bulk_resync_timer >= 600) {
        s_bulk_resync_timer = 0;
        if (!can_sniffer_is_active()) {
            hu_protocol_send_doors(&s_current_state.doors);
            hu_protocol_send_central_state1(&s_current_state.config);
            hu_protocol_send_central_state2(&s_current_state.config, &s_current_state);
            if (s_current_state.audio.valid && s_current_state.audio.active_mode == 0) {
                vehicle_audio_settings_t sync_audio = s_current_state.audio;
                sync_audio.active_mode = 0;
                hu_protocol_send_audio_settings(&sync_audio);
            }
        }
    }

    // BSI alert query timeout check (500ms / 5 ticks)
    if (s_bsi_alert_query_pending) {
        if (s_bsi_alert_query_timeout_ticks > 0) {
            s_bsi_alert_query_timeout_ticks--;
        }
        if (s_bsi_alert_query_timeout_ticks == 0) {
            s_bsi_alert_query_pending = false;
            hu_protocol_send_alerts_summary(s_current_state.alerts.active_items, s_current_state.alerts.active_count);
        }
    }

    // Periodic slow resync for Radio & Media states (60 seconds / 600 ticks)
    if (++s_media_resync_timer >= 600) {
        s_media_resync_timer = 0;
        if (!can_sniffer_is_active() && !psa_source_arbiter_is_source_filtered() && s_current_state.media.radio.power_status != 0) {
            hu_protocol_send_radio_state(&s_current_state.media.radio);
            if (s_current_state.media.radio.source_mode < 0x20) {
                hu_protocol_send_radio_presets(&s_current_state.media.radio);
                if (s_current_state.media.radio.radio_text_len > 0) {
                    hu_protocol_send_radio_text(s_current_state.media.radio.radio_text, s_current_state.media.radio.radio_text_len);
                }
            } else if (s_current_state.media.radio.source_mode == 0x20 ||
                       s_current_state.media.radio.source_mode == 0x30 ||
                       s_current_state.media.radio.source_mode == 0x31) {
                hu_protocol_send_media_state(&s_current_state.media.cdc);
                if (s_current_state.media.cd_text.valid) {
                    hu_protocol_send_cd_text(&s_current_state.media.cd_text);
                }
            }
        }
    }

    // Send keep-alive packet to keep Android HU comms link alive
    hu_protocol_send_heartbeat();
}

void can_router_poll_10ms(uint32_t now_ms) {
    psa_source_arbiter_poll(now_ms);
}

const vehicle_state_t *can_router_get_state(void) {
    return &s_current_state;
}

bool can_router_reset_trip(uint8_t trip_index) {
    return vehicle_profile_reset_trip(trip_index);
}

bool can_router_query_alert_journal(void) {
    /* Immediately respond with cached summary / empty clearance frame per Section 8 */
    hu_protocol_send_alerts_summary(s_current_state.alerts.active_items, s_current_state.alerts.active_count);
    s_bsi_alert_query_pending = true;
    s_bsi_alert_query_timeout_ticks = 5; /* 5 * 100ms = 500ms */
    return vehicle_profile_query_alerts();
}

bool can_router_set_car_config(uint8_t cmd_id, uint8_t setting_id, uint8_t value) {
    if (can_router_is_bus_sleeping()) {
        return false;
    }
    bool ok = vehicle_profile_set_car_config(cmd_id, setting_id, value, &s_current_state.config);
    if (ok) {
        s_current_state.dirty.config = false;
        hu_protocol_send_central_state1(&s_current_state.config);
        hu_protocol_send_central_state2(&s_current_state.config, &s_current_state);
        s_last_sent_state.config = s_current_state.config;
    }
    return ok;
}

bool can_router_is_bus_sleeping(void) {
    return s_can_bus_sleeping;
}

void can_router_notify_wake(void) {
    if (s_can_bus_sleeping) {
        hal_gpio_write(GPIO_PIN_CAN_STBY, false);
        s_can_bus_sleeping = false;
    }
    s_can_inactivity_ticks = 0;
}

void can_router_notify_can_fault(void) {
    s_valid_can_rx_count = 0;
    hal_can_set_silent(true);
}
