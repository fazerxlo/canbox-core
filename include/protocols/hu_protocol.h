#ifndef HU_PROTOCOL_H
#define HU_PROTOCOL_H

#include <stdint.h>
#include "core/can_router.h"

#ifdef __cplusplus
extern "C" {
#endif

void hu_protocol_init(void);
void hu_protocol_feed_byte(uint8_t byte);
void hu_protocol_send_heartbeat(void);
void hu_protocol_send_wheel_key(const vehicle_wheel_t *wheel);
void hu_protocol_send_panel_key(const vehicle_panel_key_t *panel_key);
void hu_protocol_send_doors(const vehicle_doors_t *doors);
void hu_protocol_send_climate(const vehicle_climate_t *climate);
void hu_protocol_send_telemetry(uint16_t speed, uint16_t rpm, int16_t angle);
void hu_protocol_send_telemetry_state(const vehicle_state_t *state);
void hu_protocol_send_tpms(const vehicle_tpms_t *tpms);
void hu_protocol_send_tpms_numeric(const vehicle_tpms_t *tpms);
void hu_protocol_send_tpms_discrete(const vehicle_tpms_t *tpms);
void hu_protocol_send_trip_instant(const vehicle_trip_t *trip);
void hu_protocol_send_trip1(const vehicle_trip_t *trip);
void hu_protocol_send_trip2(const vehicle_trip_t *trip);
void hu_protocol_send_radar(const vehicle_radar_t *radar);
void hu_protocol_send_reverse(bool reverse_active);
void hu_protocol_send_steering_angle(int16_t angle_deg);
void hu_protocol_send_alert_single(const vehicle_alert_item_t *alert);
void hu_protocol_send_alerts_summary(const vehicle_alert_item_t *alerts, uint8_t count);
void hu_protocol_send_audio_settings(const vehicle_audio_settings_t *audio);
void hu_protocol_send_dsp_state(const vehicle_audio_settings_t *audio);
void hu_protocol_send_radio_state(const vehicle_radio_t *radio);
void hu_protocol_send_radio_text(const char *text, uint8_t len);
void hu_protocol_send_radio_presets(const vehicle_radio_t *radio);
void hu_protocol_send_media_state(const vehicle_cdc_t *cdc);
void hu_protocol_send_cd_text(const vehicle_cd_text_t *cd_text);
void hu_protocol_send_cd_list(const vehicle_cd_list_t *cd_list);
void hu_protocol_send_feature_enables(const uint8_t *feat1, const uint8_t *feat2);
void hu_protocol_send_central_state1(const vehicle_config_t *config);
void hu_protocol_send_central_state2(const vehicle_config_t *config, const vehicle_state_t *state);
void hu_protocol_send_sniffer_packet(uint8_t subtype, const uint8_t *payload, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* HU_PROTOCOL_H */

