#include "protocols/hu_protocol.h"
#include "protocols/hu_protocol_driver.h"
#include "core/canbox_config.h"
#include <stddef.h>

#if (CANBOX_PROTOCOL) == CANBOX_PROTO_HIWORLD

extern const hu_protocol_driver_t g_hu_protocol_hiworld;

void hu_protocol_init(void) {
    if (g_hu_protocol_hiworld.init) {
        g_hu_protocol_hiworld.init();
    }
}

bool hu_protocol_set_active(hu_protocol_id_t protocol_id) {
    if (protocol_id == HU_PROTOCOL_HIWORLD) {
        if (g_hu_protocol_hiworld.init) {
            g_hu_protocol_hiworld.init();
        }
        return true;
    }
    return false;
}

const hu_protocol_driver_t *hu_protocol_get_active(void) {
    return &g_hu_protocol_hiworld;
}

void hu_protocol_feed_byte(uint8_t byte) {
    if (g_hu_protocol_hiworld.feed_byte) g_hu_protocol_hiworld.feed_byte(byte);
}

void hu_protocol_send_wheel_key(const vehicle_wheel_t *wheel) {
    if (g_hu_protocol_hiworld.send_wheel_key) g_hu_protocol_hiworld.send_wheel_key(wheel);
}

void hu_protocol_send_panel_key(const vehicle_panel_key_t *panel_key) {
    if (g_hu_protocol_hiworld.send_panel_key) g_hu_protocol_hiworld.send_panel_key(panel_key);
}

void hu_protocol_send_doors(const vehicle_doors_t *doors) {
    if (g_hu_protocol_hiworld.send_doors) g_hu_protocol_hiworld.send_doors(doors);
}

void hu_protocol_send_climate(const vehicle_climate_t *climate) {
    if (g_hu_protocol_hiworld.send_climate) g_hu_protocol_hiworld.send_climate(climate);
}

void hu_protocol_send_telemetry(uint16_t speed, uint16_t rpm, int16_t angle) {
    if (g_hu_protocol_hiworld.send_telemetry) g_hu_protocol_hiworld.send_telemetry(speed, rpm, angle);
}

void hu_protocol_send_telemetry_state(const vehicle_state_t *state) {
    if (g_hu_protocol_hiworld.send_telemetry_state) g_hu_protocol_hiworld.send_telemetry_state(state);
}

void hu_protocol_send_tpms(const vehicle_tpms_t *tpms) {
    if (g_hu_protocol_hiworld.send_tpms) g_hu_protocol_hiworld.send_tpms(tpms);
}

void hu_protocol_send_tpms_numeric(const vehicle_tpms_t *tpms) {
    if (g_hu_protocol_hiworld.send_tpms_numeric) g_hu_protocol_hiworld.send_tpms_numeric(tpms);
}

void hu_protocol_send_tpms_discrete(const vehicle_tpms_t *tpms) {
    if (g_hu_protocol_hiworld.send_tpms_discrete) g_hu_protocol_hiworld.send_tpms_discrete(tpms);
}

void hu_protocol_send_trip_instant(const vehicle_trip_t *trip) {
    if (g_hu_protocol_hiworld.send_trip_instant) g_hu_protocol_hiworld.send_trip_instant(trip);
}

void hu_protocol_send_trip1(const vehicle_trip_t *trip) {
    if (g_hu_protocol_hiworld.send_trip1) g_hu_protocol_hiworld.send_trip1(trip);
}

void hu_protocol_send_trip2(const vehicle_trip_t *trip) {
    if (g_hu_protocol_hiworld.send_trip2) g_hu_protocol_hiworld.send_trip2(trip);
}

void hu_protocol_send_radar(const vehicle_radar_t *radar) {
    if (g_hu_protocol_hiworld.send_radar) g_hu_protocol_hiworld.send_radar(radar);
}

void hu_protocol_send_reverse(bool reverse_active) {
    (void)reverse_active;
}

void hu_protocol_send_steering_angle(int16_t angle_deg) {
    if (g_hu_protocol_hiworld.send_steering_angle) g_hu_protocol_hiworld.send_steering_angle(angle_deg);
}

void hu_protocol_send_alert_single(const vehicle_alert_item_t *alert) {
    if (g_hu_protocol_hiworld.send_alert_single) g_hu_protocol_hiworld.send_alert_single(alert);
}

void hu_protocol_send_alerts_summary(const vehicle_alert_item_t *alerts, uint8_t count) {
    if (g_hu_protocol_hiworld.send_alerts_summary) g_hu_protocol_hiworld.send_alerts_summary(alerts, count);
}

void hu_protocol_send_audio_settings(const vehicle_audio_settings_t *audio) {
    if (g_hu_protocol_hiworld.send_audio_settings) g_hu_protocol_hiworld.send_audio_settings(audio);
}

void hu_protocol_send_dsp_state(const vehicle_audio_settings_t *audio) {
    hu_protocol_send_audio_settings(audio);
}

void hu_protocol_send_radio_state(const vehicle_radio_t *radio) {
    if (g_hu_protocol_hiworld.send_radio_state) g_hu_protocol_hiworld.send_radio_state(radio);
}

void hu_protocol_send_radio_text(const char *text, uint8_t len) {
    if (g_hu_protocol_hiworld.send_radio_text) g_hu_protocol_hiworld.send_radio_text(text, len);
}

void hu_protocol_send_radio_presets(const vehicle_radio_t *radio) {
    if (g_hu_protocol_hiworld.send_radio_presets) g_hu_protocol_hiworld.send_radio_presets(radio);
}

void hu_protocol_send_media_state(const vehicle_cdc_t *cdc) {
    if (g_hu_protocol_hiworld.send_media_state) g_hu_protocol_hiworld.send_media_state(cdc);
}

void hu_protocol_send_cd_text(const vehicle_cd_text_t *cd_text) {
    if (g_hu_protocol_hiworld.send_cd_text) g_hu_protocol_hiworld.send_cd_text(cd_text);
}

void hu_protocol_send_cd_list(const vehicle_cd_list_t *cd_list) {
    if (g_hu_protocol_hiworld.send_cd_list) g_hu_protocol_hiworld.send_cd_list(cd_list);
}

void hu_protocol_send_feature_enables(const uint8_t *feat1, const uint8_t *feat2) {
    if (g_hu_protocol_hiworld.send_feature_enables) g_hu_protocol_hiworld.send_feature_enables(feat1, feat2);
}

void hu_protocol_send_central_state1(const vehicle_config_t *config) {
    if (g_hu_protocol_hiworld.send_central_state1) g_hu_protocol_hiworld.send_central_state1(config);
}

void hu_protocol_send_central_state2(const vehicle_config_t *config, const vehicle_state_t *state) {
    if (g_hu_protocol_hiworld.send_central_state2) g_hu_protocol_hiworld.send_central_state2(config, state);
}

void hu_protocol_send_sniffer_packet(uint8_t subtype, const uint8_t *payload, size_t len) {
    if (g_hu_protocol_hiworld.send_sniffer_packet) g_hu_protocol_hiworld.send_sniffer_packet(subtype, payload, len);
}

void hu_protocol_send_heartbeat(void) {
    if (g_hu_protocol_hiworld.send_heartbeat) g_hu_protocol_hiworld.send_heartbeat();
}

#else

#include <stdlib.h>
#include <string.h>

#if CANBOX_HAS_PROTO_RAISE
extern const hu_protocol_driver_t g_hu_protocol_raise;
#endif
#if CANBOX_HAS_PROTO_HIWORLD
extern const hu_protocol_driver_t g_hu_protocol_hiworld;
#endif
#if CANBOX_HAS_PROTO_BAGOO
extern const hu_protocol_driver_t g_hu_protocol_bagoo;
#endif

static const hu_protocol_driver_t *s_available_protocols[] = {
#if CANBOX_HAS_PROTO_RAISE
    [HU_PROTOCOL_RAISE]   = &g_hu_protocol_raise,
#else
    [HU_PROTOCOL_RAISE]   = NULL,
#endif
#if CANBOX_HAS_PROTO_HIWORLD
    [HU_PROTOCOL_HIWORLD] = &g_hu_protocol_hiworld,
#else
    [HU_PROTOCOL_HIWORLD] = NULL,
#endif
#if CANBOX_HAS_PROTO_BAGOO
    [HU_PROTOCOL_BAGOO]   = &g_hu_protocol_bagoo,
#else
    [HU_PROTOCOL_BAGOO]   = NULL,
#endif
};

#if CANBOX_HAS_PROTO_HIWORLD
static const hu_protocol_driver_t *s_active_driver = &g_hu_protocol_hiworld;
#elif CANBOX_HAS_PROTO_RAISE
static const hu_protocol_driver_t *s_active_driver = &g_hu_protocol_raise;
#elif CANBOX_HAS_PROTO_BAGOO
static const hu_protocol_driver_t *s_active_driver = &g_hu_protocol_bagoo;
#else
static const hu_protocol_driver_t *s_active_driver = NULL;
#endif

void hu_protocol_init(void) {
#if defined(PLATFORM_LINUX)
    const char *proto_env = getenv("CANBOX_HU_PROTOCOL");
    if (proto_env && proto_env[0] != '\0') {
        if (strcasecmp(proto_env, "raise") == 0 || strcasecmp(proto_env, "rzc") == 0) {
            hu_protocol_set_active(HU_PROTOCOL_RAISE);
            return;
        } else if (strcasecmp(proto_env, "hiworld") == 0) {
            hu_protocol_set_active(HU_PROTOCOL_HIWORLD);
            return;
        } else if (strcasecmp(proto_env, "bagoo") == 0 || strcasecmp(proto_env, "psa15") == 0) {
            hu_protocol_set_active(HU_PROTOCOL_BAGOO);
            return;
        }
    }
#endif
    if (s_active_driver && s_active_driver->init) {
        s_active_driver->init();
    }
}

bool hu_protocol_set_active(hu_protocol_id_t protocol_id) {
    if (protocol_id >= HU_PROTOCOL_COUNT) {
        return false;
    }
    if (s_available_protocols[protocol_id] == NULL) {
        return false;
    }
    s_active_driver = s_available_protocols[protocol_id];
    if (s_active_driver->init) {
        s_active_driver->init();
    }
    return true;
}

const hu_protocol_driver_t *hu_protocol_get_active(void) {
    return s_active_driver;
}

void hu_protocol_feed_byte(uint8_t byte) {
    if (s_active_driver && s_active_driver->feed_byte) {
        s_active_driver->feed_byte(byte);
    }
}

void hu_protocol_send_wheel_key(const vehicle_wheel_t *wheel) {
    if (s_active_driver && s_active_driver->send_wheel_key) {
        s_active_driver->send_wheel_key(wheel);
    }
}

void hu_protocol_send_panel_key(const vehicle_panel_key_t *panel_key) {
    if (s_active_driver && s_active_driver->send_panel_key) {
        s_active_driver->send_panel_key(panel_key);
    }
}

void hu_protocol_send_doors(const vehicle_doors_t *doors) {
    if (s_active_driver && s_active_driver->send_doors) {
        s_active_driver->send_doors(doors);
    }
}

void hu_protocol_send_climate(const vehicle_climate_t *climate) {
    if (s_active_driver && s_active_driver->send_climate) {
        s_active_driver->send_climate(climate);
    }
}

void hu_protocol_send_telemetry(uint16_t speed, uint16_t rpm, int16_t angle) {
    if (s_active_driver && s_active_driver->send_telemetry) {
        s_active_driver->send_telemetry(speed, rpm, angle);
    }
}

void hu_protocol_send_telemetry_state(const vehicle_state_t *state) {
    if (s_active_driver && s_active_driver->send_telemetry_state) {
        s_active_driver->send_telemetry_state(state);
    }
}

void hu_protocol_send_tpms(const vehicle_tpms_t *tpms) {
    if (s_active_driver && s_active_driver->send_tpms) {
        s_active_driver->send_tpms(tpms);
    }
}

void hu_protocol_send_tpms_numeric(const vehicle_tpms_t *tpms) {
    if (s_active_driver && s_active_driver->send_tpms_numeric) {
        s_active_driver->send_tpms_numeric(tpms);
    }
}

void hu_protocol_send_tpms_discrete(const vehicle_tpms_t *tpms) {
    if (s_active_driver && s_active_driver->send_tpms_discrete) {
        s_active_driver->send_tpms_discrete(tpms);
    }
}

void hu_protocol_send_trip_instant(const vehicle_trip_t *trip) {
    if (s_active_driver && s_active_driver->send_trip_instant) {
        s_active_driver->send_trip_instant(trip);
    }
}

void hu_protocol_send_trip1(const vehicle_trip_t *trip) {
    if (s_active_driver && s_active_driver->send_trip1) {
        s_active_driver->send_trip1(trip);
    }
}

void hu_protocol_send_trip2(const vehicle_trip_t *trip) {
    if (s_active_driver && s_active_driver->send_trip2) {
        s_active_driver->send_trip2(trip);
    }
}

void hu_protocol_send_radar(const vehicle_radar_t *radar) {
    if (s_active_driver && s_active_driver->send_radar) {
        s_active_driver->send_radar(radar);
    }
}

void hu_protocol_send_reverse(bool reverse_active) {
    if (s_active_driver && s_active_driver->send_reverse) {
        s_active_driver->send_reverse(reverse_active);
    }
}

void hu_protocol_send_steering_angle(int16_t angle_deg) {
    if (s_active_driver && s_active_driver->send_steering_angle) {
        s_active_driver->send_steering_angle(angle_deg);
    }
}

void hu_protocol_send_alert_single(const vehicle_alert_item_t *alert) {
    if (s_active_driver && s_active_driver->send_alert_single) {
        s_active_driver->send_alert_single(alert);
    }
}

void hu_protocol_send_alerts_summary(const vehicle_alert_item_t *alerts, uint8_t count) {
    if (s_active_driver && s_active_driver->send_alerts_summary) {
        s_active_driver->send_alerts_summary(alerts, count);
    }
}

void hu_protocol_send_audio_settings(const vehicle_audio_settings_t *audio) {
    if (s_active_driver && s_active_driver->send_audio_settings) {
        s_active_driver->send_audio_settings(audio);
    }
}

void hu_protocol_send_dsp_state(const vehicle_audio_settings_t *audio) {
    hu_protocol_send_audio_settings(audio);
}

void hu_protocol_send_radio_state(const vehicle_radio_t *radio) {
    if (s_active_driver && s_active_driver->send_radio_state) {
        s_active_driver->send_radio_state(radio);
    }
}

void hu_protocol_send_radio_text(const char *text, uint8_t len) {
    if (s_active_driver && s_active_driver->send_radio_text) {
        s_active_driver->send_radio_text(text, len);
    }
}

void hu_protocol_send_radio_presets(const vehicle_radio_t *radio) {
    if (s_active_driver && s_active_driver->send_radio_presets) {
        s_active_driver->send_radio_presets(radio);
    }
}

void hu_protocol_send_media_state(const vehicle_cdc_t *cdc) {
    if (s_active_driver && s_active_driver->send_media_state) {
        s_active_driver->send_media_state(cdc);
    }
}

void hu_protocol_send_cd_text(const vehicle_cd_text_t *cd_text) {
    if (s_active_driver && s_active_driver->send_cd_text) {
        s_active_driver->send_cd_text(cd_text);
    }
}

void hu_protocol_send_cd_list(const vehicle_cd_list_t *cd_list) {
    if (s_active_driver && s_active_driver->send_cd_list) {
        s_active_driver->send_cd_list(cd_list);
    }
}

void hu_protocol_send_feature_enables(const uint8_t *feat1, const uint8_t *feat2) {
    if (s_active_driver && s_active_driver->send_feature_enables) {
        s_active_driver->send_feature_enables(feat1, feat2);
    }
}

void hu_protocol_send_central_state1(const vehicle_config_t *config) {
    if (s_active_driver && s_active_driver->send_central_state1) {
        s_active_driver->send_central_state1(config);
    }
}

void hu_protocol_send_central_state2(const vehicle_config_t *config, const vehicle_state_t *state) {
    if (s_active_driver && s_active_driver->send_central_state2) {
        s_active_driver->send_central_state2(config, state);
    }
}

void hu_protocol_send_sniffer_packet(uint8_t subtype, const uint8_t *payload, size_t len) {
    if (s_active_driver && s_active_driver->send_sniffer_packet) {
        s_active_driver->send_sniffer_packet(subtype, payload, len);
    }
}

void hu_protocol_send_heartbeat(void) {
    if (s_active_driver && s_active_driver->send_heartbeat) {
        s_active_driver->send_heartbeat();
    }
}

#endif

