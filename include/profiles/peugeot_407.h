#ifndef PEUGEOT_407_H
#define PEUGEOT_407_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "core/can_router.h"

#ifdef __cplusplus
extern "C" {
#endif

/* PSA CAN Identifiers (Comfort CAN @ 125 kbps) */
#define PSA_CAN_ID_REVERSE_IGNITION 0x036
#define PSA_CAN_ID_FAST_DYNAMIC     0x0B6
#define PSA_CAN_ID_TEXTE_RADIO      0x0A4
#define PSA_CAN_ID_EMF_FC_09F       0x09F  /* MDF ISO-TP Flow Control for Radio Text 0x0A4 */
#define PSA_CAN_ID_RADAR_0E1        0x0E1
#define PSA_CAN_ID_STEERING_ANGLE   0x0E6
#define PSA_CAN_ID_STEERING_SAS_10B 0x10B  /* BSI-routed SAS angle (CAN Comfort 125 kbps) */
#define PSA_CAN_ID_BSI_SLOW_DATA    0x0F6
#define PSA_CAN_ID_STALK_BUTTONS    0x0F6
#define PSA_CAN_ID_ALERT_JOURNAL    0x120
#define PSA_CAN_ID_STATION_LIST_125 0x125
#define PSA_CAN_ID_COMBINE_128      0x128
#define PSA_CAN_ID_BSI_CLIM_12D     0x12D
#define PSA_CAN_ID_EMF_FC_11F       0x11F  /* MDF ISO-TP Flow Control for Station List 0x125 */
#define PSA_CAN_ID_ALERT_QUERY      0x39B
#define PSA_CAN_ID_BSI_GAUGES       0x161
#define PSA_CAN_ID_MAINTENANCE_3A7  0x3A7
#define PSA_CAN_ID_FUEL_RANGE_TEMP  0x165
#define PSA_CAN_ID_ETAT_AUTORADIO   0x165
#define PSA_CAN_ID_CONSOLE_3E5      0x3E5
#define PSA_CAN_ID_ALERTS_INDICATORS 0x168
#define PSA_CAN_ID_CDC_MODES_1A0    0x1A0  /* Blaupunkt 7-ID CDC mode status (DLC 2, e.g. 92 00 @ 500 ms) */
#define PSA_CAN_ID_ALERT_MESSAGE    0x1A1
#define PSA_CAN_ID_TRIP1            0x1A5
#define PSA_CAN_ID_RD4_VOLUME       0x1A5
#define PSA_CAN_ID_VOLUME_RADIO     0x1A5
#define PSA_CAN_ID_CRUISE_CONTROL   0x1A8
#define PSA_CAN_ID_CLIMATE_HVAC     0x1D0
#define PSA_CAN_ID_ETAT_CLIMAV_1E3  0x1E3
#define PSA_CAN_ID_RD4_AUDIO_SETTINGS 0x1E5
#define PSA_CAN_ID_REGLAGES_SON     0x1E5
#define PSA_CAN_ID_STALK_21F        0x21F
#define PSA_CAN_ID_DOORS_BODY_220   0x220
#define PSA_CAN_ID_DOORS_BODY       0x220
#define PSA_CAN_ID_TRIP_INSTANT     0x221
#define PSA_CAN_ID_ETAT_TUNER       0x225
#define PSA_CAN_ID_SWITCH_LEDS_227  0x227
#define PSA_CAN_ID_DOOR_ECU_L_24C   0x24C  /* Left Door ECU (DLC 5, 100 ms): B4[5] = heated mirror active */
#define PSA_CAN_ID_DOOR_ECU_R_28C   0x28C  /* Right Door ECU (DLC 5, 100 ms): B4[5] = heated mirror active */
#define PSA_CAN_ID_CLOCK_228        0x228
#define PSA_CAN_ID_BSI_PERSO_REQ_15B 0x15B
#define PSA_CAN_ID_MDF_STATUS_0DF   0x0DF
#define PSA_CAN_ID_MDF_CLIM_REQ_1ED 0x1ED
#define PSA_CAN_ID_MDF_TRIP_CMD_167 0x167
#define PSA_CAN_ID_MDF_TRIP_3F6     0x3F6
#define PSA_CAN_ID_MDF_DIAG_525     0x525

/* Virtual MDF / Cluster Matrix Trip Page Masks (0x167 Byte 0) */
#define PSA_MDF_TRIP_PAGE_IDLE      0x08
#define PSA_MDF_TRIP_PAGE_INSTANT   0x09
#define PSA_MDF_TRIP_PAGE_TRIP1     0x0A
#define PSA_MDF_TRIP_PAGE_TRIP2     0x0C
#define PSA_CAN_ID_TRIP2_ODB        0x261
#define PSA_CAN_ID_INFO_TUNER       0x265
#define PSA_CAN_ID_FRONT_RADAR_AAS  0x270
#define PSA_CAN_ID_TRIP1_ODB        0x2A1
#define PSA_CAN_ID_TRIP2            0x2A5
#define PSA_CAN_ID_NOM_STATION      0x2A5
#define PSA_CAN_ID_TPMS_STATUS_1E1  0x1E1
#define PSA_CAN_ID_TPMS_PRESSURES_3A1 0x3A1
#define PSA_CAN_ID_BSI_PERSO_361    0x361
#define PSA_CAN_ID_BSI_PROFILES_260 0x260
#define PSA_CAN_ID_RDS_NAME         0x396
#define PSA_CAN_ID_CD_TRAY_325      0x325
#define PSA_CAN_ID_CD_DISC_INFO_365 0x365
#define PSA_CAN_ID_CD_PLAY_3A5      0x3A5
#define PSA_CAN_ID_CD_CHANGER       0x3A6

/* --------------------------------------------------------------------------
 * 1.1 Steering Column Stalk & Buttons
 * -------------------------------------------------------------------------- */
typedef enum {
    PSA_STALK_KEY_VOL_UP       = 0x14,
    PSA_STALK_KEY_VOL_DOWN     = 0x15,
    PSA_STALK_KEY_MUTE         = 0x12,
    PSA_STALK_KEY_PREV         = 0x17,
    PSA_STALK_KEY_NEXT         = 0x18,
    PSA_STALK_KEY_SRC          = 0x11,
    PSA_STALK_KEY_OK           = 0x19,
    PSA_STALK_KEY_DARK         = 0x20,
    PSA_STALK_KEY_TEL_HANGUP   = 0x31,
    PSA_STALK_KEY_TEL_ANSWER   = 0x32,
    PSA_STALK_KEY_SCROLL_UP    = 0x42,
    PSA_STALK_KEY_SCROLL_DOWN  = 0x43,
    PSA_STALK_KEY_MENU         = 0x54,
    PSA_STALK_KEY_ESC          = 0x60,
    PSA_STALK_KEY_TRIP         = 0x07,
    PSA_STALK_KEY_LEFT_TIP     = 0x40
} psa_stalk_key_id_t;

typedef struct {
    uint8_t prev_b0;
    uint8_t prev_b1;
    uint8_t prev_b2;
    uint8_t prev_rotary;
    bool    rotary_init;
    uint8_t prev_trip_tip;
    uint8_t prev_left_tip;
} psa_stalk_state_t;

typedef void (*psa_stalk_key_callback_t)(uint8_t key_id, uint8_t state);

void psa_stalk_init(psa_stalk_state_t *st);
void psa_stalk_process_can_ex(psa_stalk_state_t *st, const uint8_t *data, uint8_t dlc, psa_stalk_key_callback_t send_key);
void psa_stalk_process_can(const uint8_t *data, uint8_t dlc, psa_stalk_key_callback_t send_key);
void psa_decode_stalk_0x21f_ex(psa_stalk_state_t *st, const uint8_t *data, uint8_t dlc, psa_stalk_key_callback_t send_key);
void psa_decode_stalk_0x21f(const uint8_t *data, uint8_t dlc, psa_stalk_key_callback_t send_key);
void psa_decode_stalk_tip_0x221_ex(psa_stalk_state_t *st, const uint8_t *data, uint8_t dlc, psa_stalk_key_callback_t send_key);
void psa_decode_stalk_tip_0x221(const uint8_t *data, uint8_t dlc, psa_stalk_key_callback_t send_key);

/* --------------------------------------------------------------------------
 * 1.1b RD4 Center Console & Fascia Buttons (0x3E5 only)
 * -------------------------------------------------------------------------- */
typedef enum {
    PSA_PANEL_KEY_NONE     = 0x00,
    PSA_PANEL_KEY_TEL      = 0x2B,  /* TEL / PHONE (OEM Hiworld Cmd 0x21: 0x2B); verified in SVT on physical box */
    PSA_PANEL_KEY_DARK     = 0x07,  /* DARK  (screen off / dim)  CMD 0x21 key 0x07 */
    PSA_PANEL_KEY_UP       = 0x17,
    PSA_PANEL_KEY_DOWN     = 0x18,
    PSA_PANEL_KEY_LEFT     = 0x19,
    PSA_PANEL_KEY_RIGHT    = 0x1A,
    PSA_PANEL_KEY_OK       = 0x24,
    PSA_PANEL_KEY_ESC      = 0x25,
    PSA_PANEL_KEY_CLIM     = 0x28,  /* CLIM  key 0x28 */
    PSA_PANEL_KEY_MENU     = 0x2E,
    PSA_PANEL_KEY_AUDIO    = 0x31,  /* AUDIO key 0x31 */
    PSA_PANEL_KEY_TRIP     = 0x40   /* TRIP  key 0x40 */
} psa_panel_key_id_t;

typedef struct {
    uint8_t active_key;
} psa_console_state_t;

typedef void (*psa_panel_key_callback_t)(uint8_t key_id, uint8_t state);

void psa_console_init(psa_console_state_t *st);
void psa_decode_console_0x3e5_ex(psa_console_state_t *st, const uint8_t *data, uint8_t dlc, psa_panel_key_callback_t send_key);
void psa_decode_console_0x3e5(const uint8_t *data, uint8_t dlc, psa_panel_key_callback_t send_key);

/* --------------------------------------------------------------------------
 * 1.2 Dual-Zone Climate Control (HVAC)
 * -------------------------------------------------------------------------- */
typedef struct {
    bool    power;
    bool    ac_compressor;
    bool    recirculation;
    bool    aqs_auto;
    bool    auto_mode;
    bool    dual_mode;
    bool    rear_defrost;
    bool    front_max_defrost;
    bool    ac_max;
    uint8_t fan_speed;       /* 0..8 */
    uint8_t driver_temp_raw; /* 0x00=LO, 0xFF=HI, 28..60 in 0.5 deg C */
    uint8_t pass_temp_raw;   /* 0x00=LO, 0xFF=HI, 28..60 in 0.5 deg C */
    bool    driver_wind_up;
    bool    driver_wind_face;
    bool    driver_wind_down;
    bool    pass_wind_up;
    bool    pass_wind_face;
    bool    pass_wind_down;
} hvac_state_t;

typedef void (*canbox_uart_tx_fn)(const uint8_t *buf, size_t len);

#define HIWORLD_CMD_CAR_AC_STATE 0x31

void psa_decode_hvac_0x1d0(const uint8_t *data, uint8_t dlc, hvac_state_t *st);

void psa_hvac_init(void);
void psa_hvac_process_can_0x1d0(vehicle_climate_t *climate, const uint8_t *data, uint8_t dlc);
void psa_hvac_process_can_0x1e3(vehicle_climate_t *climate, const uint8_t *data, uint8_t dlc);
void psa_hvac_process_can_0x12d(vehicle_climate_t *climate, const uint8_t *data, uint8_t dlc);
void psa_hvac_process_can_0x227(vehicle_climate_t *climate, const uint8_t *data, uint8_t dlc);
void psa_hvac_decode_frame(const can_frame_t *frame, vehicle_state_t *state);
void psa_hvac_get_dpf_signals(bool *have_227, bool *led_227, bool *mirror_24c, bool *mirror_28c, bool *relay_12d);
void psa_dpf_periodic_100ms(vehicle_state_t *state);
bool psa_dpf_is_active(void);

/* --------------------------------------------------------------------------
 * 1.3 Ultrasonic Parking Sensors (Front & Rear AAS)
 * Polarity (RT4 SW 8.31 mmi_alerts.out): 0x00 = closest/STOP .. 0x06 = far, 0x07 -> 0xFF clear
 * -------------------------------------------------------------------------- */
#define PSA_RADAR_DIST_UNDER_30CM 0x00
#define PSA_RADAR_DIST_30_60CM    0x01
#define PSA_RADAR_DIST_60_90CM    0x02
#define PSA_RADAR_DIST_90_120CM   0x03
#define PSA_RADAR_DIST_OVER_120CM 0x04
#define PSA_RADAR_DIST_INACTIVE   0xFF

void psa_decode_aas_rear_0x260(const uint8_t *data, uint8_t dlc, uint8_t *rl, uint8_t *rc, uint8_t *rr);
void psa_decode_aas_front_0x270(const uint8_t *data, uint8_t dlc, uint8_t *fl, uint8_t *fc, uint8_t *fr);

#ifndef HIWORLD_CMD_RADAR_STATE
#define HIWORLD_CMD_RADAR_STATE  0x41
#endif

typedef vehicle_radar_t psa_radar_state_t;

uint8_t psa_radar_map_zone(uint8_t raw3bit);
void psa_radar_process_can_0x0e1(vehicle_radar_t *radar, const uint8_t *data, uint8_t dlc);
void psa_radar_process_can_0x260(vehicle_radar_t *radar, const uint8_t *data, uint8_t dlc);
void psa_radar_process_can_0x270(vehicle_radar_t *radar, const uint8_t *data, uint8_t dlc);
void psa_radar_decode_frame(const can_frame_t *frame, vehicle_state_t *state);

/* --------------------------------------------------------------------------
 * 1.4 Trip Computer & Engine Telemetry
 * -------------------------------------------------------------------------- */
void psa_decode_trip_0x165(const uint8_t *data, uint8_t dlc,
                           uint16_t *instant_fuel, uint16_t *range_dte,
                           uint16_t *dest_dist, uint8_t *ext_temp_raw);
void psa_decode_trip1_0x1a5(const uint8_t *data, uint8_t dlc,
                            uint16_t *dist, uint16_t *avg_fuel, uint16_t *avg_speed);
void psa_decode_trip2_0x2a5(const uint8_t *data, uint8_t dlc,
                            uint16_t *dist, uint16_t *avg_fuel, uint16_t *avg_speed);

void psa_decode_reverse_0x036(const uint8_t *data, uint8_t dlc, bool *reverse_active);
void psa_decode_reverse_0x0f6(const uint8_t *data, uint8_t dlc, bool *reverse_active);
void psa_reverse_set_hardware_trigger(bool reverse_active);

#ifndef HIWORLD_SOF1
#define HIWORLD_SOF1        0x5A
#define HIWORLD_SOF2        0xA5
#endif
#define HIWORLD_CMD_ECU_P0  0x13
#define HIWORLD_CMD_ECU_P1  0x14
#define HIWORLD_CMD_ECU_P2  0x15

typedef vehicle_trip_t psa_trip_state_t;

bool psa_trip_process_can_0x221(vehicle_trip_t *trip, const uint8_t *data, uint8_t dlc);
bool psa_trip_process_can_0x2a1(vehicle_trip_t *trip, const uint8_t *data, uint8_t dlc);
bool psa_trip_process_can_0x261(vehicle_trip_t *trip, const uint8_t *data, uint8_t dlc);
void psa_trip_decode_frame(const can_frame_t *frame, vehicle_state_t *state);

void psa_engine_process_can_0x0b6(vehicle_state_t *state, const uint8_t *data, uint8_t dlc);
void psa_engine_decode_frame(const can_frame_t *frame, vehicle_state_t *state);
void psa_bsi_process_can_0x0f6(vehicle_state_t *state, const uint8_t *data, uint8_t dlc);
void psa_bsi_process_can_0x161(vehicle_state_t *state, const uint8_t *data, uint8_t dlc);
void psa_maint_process_can_0x3a7(vehicle_state_t *state, const uint8_t *data, uint8_t dlc);

void psa_stalk_process_tip_0x221(vehicle_wheel_t *wheel, const uint8_t *data, uint8_t dlc);

bool build_psa_trip_reset_frame(uint8_t trip_index, can_frame_t *out_frame);
hal_status_t psa_trip_send_reset(uint8_t trip_index);

/* --------------------------------------------------------------------------
 * 1.5 Doors & Body Status
 * -------------------------------------------------------------------------- */
#ifndef HIWORLD_CMD_DOOR
#define HIWORLD_CMD_DOOR    0x12
#endif

typedef struct {
    bool driver_door;
    bool pass_door;
    bool rear_left_door;
    bool rear_right_door;
    bool trunk;
    bool hood;
    bool handbrake;
    bool rear_window;
    bool fuel_flap;
    bool auto_rear_wiper;
    bool auto_locking;
    bool parking_radar_enabled;
} psa_doors_body_t;

typedef vehicle_doors_t psa_doors_state_t;

void psa_doors_process_can_0x220(vehicle_doors_t *doors, bool *handbrake, const uint8_t *data, uint8_t dlc);
void psa_doors_decode_frame(const can_frame_t *frame, vehicle_state_t *state);

void psa_decode_doors_0x220(const uint8_t *data, uint8_t dlc, psa_doors_body_t *doors);
void psa_decode_doors_0x221(const uint8_t *data, uint8_t dlc, psa_doors_body_t *doors);

/* --------------------------------------------------------------------------
 * 1.6 Steering Wheel Angle & Dynamic Trajectory
 * -------------------------------------------------------------------------- */
void psa_decode_steering_angle_0x0e6(const uint8_t *data, uint8_t dlc, int16_t *angle_deci_deg);

/* --------------------------------------------------------------------------
 * 1.7 OEM JBL Sound Amplifier (DSP)
 * -------------------------------------------------------------------------- */
typedef struct {
    uint8_t bass;           /* 0..14, Neutral=7 (-7..0..+7) */
    uint8_t treble;         /* 0..14, Neutral=7 (-7..0..+7) */
    uint8_t balance;        /* 0..14, 7=Center, <7=Left, >7=Right */
    uint8_t fader;          /* 0..14, 7=Center, <7=Rear, >7=Front */
    uint8_t eq_preset;      /* 0=Custom/Off, 1=Pop, 2=Classic, 3=Electronic, 4=Jazz, 5=Vocal */
    bool    loudness;       /* Bit 4: 0x10 */
    uint8_t speed_vol_comp; /* Bits 3..0: 0..3 */
    uint8_t master_volume;  /* 0..30 */
} jbl_amplifier_state_t;

/* --------------------------------------------------------------------------
 * 1.7b RD4 Radio Volume & Audio Settings (DSP)
 * -------------------------------------------------------------------------- */
bool psa_decode_rd4_volume_0x1a5(const uint8_t *data, uint8_t dlc, vehicle_audio_settings_t *audio);
bool psa_decode_rd4_audio_settings_0x1e5(const uint8_t *data, uint8_t dlc, vehicle_audio_settings_t *audio);

/* --------------------------------------------------------------------------
 * 1.8 RD4 Radio & CD Changer Media Data
 * -------------------------------------------------------------------------- */
typedef struct {
    uint8_t disc_slot;      /* 1..6 */
    uint8_t track_num;      /* 1..99 */
    uint8_t total_tracks;   /* 1..99 */
    uint8_t elapsed_min;    /* 0..59 */
    uint8_t elapsed_sec;    /* 0..59 */
    uint8_t play_flags;     /* 0x01=Random, 0x02=Scan, 0x04=Repeat */
} cd_changer_state_t;

void psa_decode_cd_changer_0x3a6(const uint8_t *data, uint8_t dlc, cd_changer_state_t *cdc);

void psa_decode_rds_name_0x396(const uint8_t *data, uint8_t dlc, char out_name[9]);

/* Static ISO-TP Multi-frame Reassembler */
typedef struct {
    uint8_t  buffer[168]; /* >= 166 bytes for 0x125 CD-Text (0x70) and 68 bytes for 0x0A4 */
    uint16_t total_length;
    uint16_t received_length;
    uint8_t  next_sn;
    bool     active;
} psa_isotp_rx_ctx_t;

typedef enum {
    PSA_RD4_ISOTP_NONE = 0,
    PSA_RD4_ISOTP_RADIO_UPDATED,
    PSA_RD4_ISOTP_CD_TEXT_UPDATED,
    PSA_RD4_ISOTP_CD_LIST_UPDATED,
} psa_rd4_isotp_result_t;

static inline bool psa_rd4_is_connected(const vehicle_radio_t *radio) {
    return radio != NULL && radio->present;
}

static inline bool psa_rd4_is_powered(const vehicle_radio_t *radio) {
    return radio != NULL && radio->power_status != 0;
}

static inline bool psa_rd4_is_off(const vehicle_radio_t *radio) {
    return radio != NULL && radio->present && radio->power_status == 0;
}

void psa_rd4_media_init(vehicle_media_t *media, psa_isotp_rx_ctx_t *isotp);
void psa_rd4_reset_isotp(void);
void psa_on_rd4_disconnect(vehicle_state_t *state);
void psa_rd4_decode_frame(const can_frame_t *frame, vehicle_state_t *state);
void psa_rd4_process_can_0x165(vehicle_radio_t *radio, const uint8_t *data, uint8_t dlc);
void psa_rd4_process_can_0x225(vehicle_radio_t *radio, const uint8_t *data, uint8_t dlc);
void psa_rd4_process_can_0x265(vehicle_radio_t *radio, const uint8_t *data, uint8_t dlc);
void psa_rd4_process_can_0x2a5(vehicle_radio_t *radio, const uint8_t *data, uint8_t dlc);
bool psa_rd4_process_can_0x125(vehicle_radio_t *radio, psa_isotp_rx_ctx_t *isotp, const uint8_t *data, uint8_t dlc);
bool psa_rd4_process_can_0x0a4(vehicle_radio_t *radio, psa_isotp_rx_ctx_t *isotp, const uint8_t *data, uint8_t dlc);
psa_rd4_isotp_result_t psa_rd4_process_can_0x125_media(vehicle_media_t *media, psa_isotp_rx_ctx_t *isotp, const uint8_t *data, uint8_t dlc);
psa_rd4_isotp_result_t psa_rd4_process_can_0x0a4_media(vehicle_media_t *media, psa_isotp_rx_ctx_t *isotp, const uint8_t *data, uint8_t dlc);
bool psa_rd4_process_can_0x325(vehicle_cdc_t *cdc, const uint8_t *data, uint8_t dlc);
bool psa_rd4_process_can_0x365(vehicle_cdc_t *cdc, const uint8_t *data, uint8_t dlc);
bool psa_rd4_process_can_0x3a5(vehicle_cdc_t *cdc, const uint8_t *data, uint8_t dlc);
bool psa_rd4_process_can_0x3a6(vehicle_cdc_t *cdc, const uint8_t *data, uint8_t dlc);

/* --------------------------------------------------------------------------
 * 2.1 Direct TPMS Numeric Readings & Fault Classification
 * -------------------------------------------------------------------------- */
#define HIWORLD_CMD_TPMS_NUMERIC  0x66
#define HIWORLD_CMD_TPMS_DISCRETE 0x18

typedef vehicle_tpms_t psa_tpms_state_t;

void psa_tpms_init(vehicle_tpms_t *tpms);
void psa_tpms_process_can_0x3a1(vehicle_tpms_t *tpms, const uint8_t *data, uint8_t dlc);
void psa_tpms_process_can_0x1e1(vehicle_tpms_t *tpms, const uint8_t *data, uint8_t dlc);
void psa_tpms_decode_frame(const can_frame_t *frame, vehicle_state_t *state);

typedef struct {
    uint16_t pressure_dbar[4]; /* FL, FR, RL, RR in 0.1 Bar */
    int16_t  temperature_c[4]; /* FL, FR, RL, RR in deg C (-40..+215) */
    uint8_t  alarm_code[4];    /* 0=OK, 1=Low, 2=Puncture, 3=Lost, 4=LowBat */
} canbox_tpms_state_t;

/* --------------------------------------------------------------------------
 * 2.2 Stop & Start (S&S) Telemetry & Timer
 * -------------------------------------------------------------------------- */

/* --------------------------------------------------------------------------
 * 2.3 Cruise Control & Speed Memory Presets
 * -------------------------------------------------------------------------- */
void psa_decode_cruise_0x1a8(const uint8_t *data, uint8_t dlc, bool *active, uint8_t *set_speed_kmh, uint32_t *partial_odo_m);

/* --------------------------------------------------------------------------
 * 2.4 Driver Assistance & ADAS Features
 * -------------------------------------------------------------------------- */
typedef struct {
    bool    blind_spot_warning;
    bool    fatigue_coffee_cup;
    uint8_t lane_departure_state; /* 0=None, 1=Left, 2=Right */
    uint8_t speed_limit_tsr;      /* km/h */
    bool    esp_active;
    uint8_t aeb_risk_level;       /* 0=None, 1=Risk, 2=Braking */
} canbox_adas_state_t;

void psa_decode_alerts_0x168(const uint8_t *data, uint8_t dlc,
                             bool *tpms_fault, bool *tpms_underinflation,
                             bool *tpms_puncture, bool *esp_fault);

/* --------------------------------------------------------------------------
 * 2.5 Vehicle Alerts & Diagnostic Journal (Hiworld Command 0x42)
 * -------------------------------------------------------------------------- */

/* --------------------------------------------------------------------------
 * 2.6 BSI Vehicle Personalization & Configuration Options (Hiworld 0x76/0x79)
 * -------------------------------------------------------------------------- */
typedef vehicle_config_t psa_car_config_t;

void psa_car_config_init(void);
void psa_decode_config_0x361(const uint8_t *data, uint8_t dlc);
void psa_decode_config_0x260(vehicle_config_t *cfg, const uint8_t *data, uint8_t dlc);
void psa_car_config_get_feature_enables(uint8_t feat1[2], uint8_t feat2[8]);
hal_status_t psa_car_config_apply_downlink(uint8_t cmd_id, uint8_t setting_id, uint8_t val);
void psa_car_config_get_cached(vehicle_config_t *cfg);
void psa_clim_sync_1ed_from_1e3(const uint8_t *data, uint8_t dlc);
hal_status_t psa_clim_send_1ed(void);
uint8_t psa_clim_get_1ed_state(void);
void psa_car_config_notify_mdf_seen(void);
bool psa_car_config_is_mdf_present(void);
bool psa_car_config_is_cached_valid(void);
void psa_car_config_update_from_bsi(const uint8_t *data, uint8_t dlc);
void psa_car_config_periodic_100ms(void);
void psa_car_config_notify_audio_menu(bool active);
void psa_car_config_cycle_trip_page(void);
uint8_t psa_car_config_get_trip_page_mask(void);
void psa_car_config_set_trip_reset(uint8_t trip_index);
void psa_trip_init(void);
#define HIWORLD_CMD_WARNING_INFO     0x42
#define HIWORLD_CMD_DIAGNOSTIC_QUERY 0x2F

#define PSA_JOURNAL_PAYLOAD_BYTES    21
#define PSA_JOURNAL_TOTAL_BITS       168

/* Synthetic OpenCanbox Extended Alert IDs (Cmd 0xEA, 15-bit reserved range) */
#define PSA_SYNTH_ALERT_DPF_ACTIVE   0x7F01
#define PSA_SYNTH_ALERT_DPF_DONE     0x7F02

/* Canonical Hiworld Alert Presets (mOriginalType) */
#define PSA_HIWORLD_ALERT_GENERAL             0x0000
#define PSA_HIWORLD_ALERT_LOW_FUEL            0x0001
#define PSA_HIWORLD_ALERT_ENGINE_TEMP         0x0003
#define PSA_HIWORLD_ALERT_OIL_PRESSURE        0x0004
#define PSA_HIWORLD_ALERT_BRAKE_FLUID         0x0005
#define PSA_HIWORLD_ALERT_HANDBRAKE           0x0008
#define PSA_HIWORLD_ALERT_KEY_BATTERY         0x000A
#define PSA_HIWORLD_ALERT_DIRECTIONAL_LIGHTS  0x000B
#define PSA_HIWORLD_ALERT_BATTERY_CHARGE      0x000D
#define PSA_HIWORLD_ALERT_ESP                 0x000F
#define PSA_HIWORLD_ALERT_DOOR_FL             0x0011
#define PSA_HIWORLD_ALERT_DOOR_FR             0x0012
#define PSA_HIWORLD_ALERT_DOOR_REAR           0x0013
#define PSA_HIWORLD_ALERT_BOOT                0x0014
#define PSA_HIWORLD_ALERT_SERVICE_DUE         0x0061
#define PSA_HIWORLD_ALERT_DPF                 0x0064
#define PSA_HIWORLD_ALERT_GEARBOX             0x0067
#define PSA_HIWORLD_ALERT_ANTIPOLLUTION       0x0068
#define PSA_HIWORLD_ALERT_ABS                 0x0069
#define PSA_HIWORLD_ALERT_EBD                 0x006A
#define PSA_HIWORLD_ALERT_SUSPENSION_90KMH    0x006B
#define PSA_HIWORLD_ALERT_SUSPENSION_SYSTEM   0x006C
#define PSA_HIWORLD_ALERT_AUTO_LIGHTS         0x0081
#define PSA_HIWORLD_ALERT_AUTO_WIPERS         0x0083
#define PSA_HIWORLD_ALERT_TPMS_UNDER_FL       0x009A
#define PSA_HIWORLD_ALERT_TPMS_UNDER_FR       0x009B
#define PSA_HIWORLD_ALERT_TPMS_UNDER_RR       0x009C
#define PSA_HIWORLD_ALERT_TPMS_UNDER_RL       0x009D
#define PSA_HIWORLD_ALERT_TPMS_PUNCTURE_FL    0x009E
#define PSA_HIWORLD_ALERT_TPMS_PUNCTURE_FR    0x009F
#define PSA_HIWORLD_ALERT_TPMS_PUNCTURE_REAR  0x00A0
#define PSA_HIWORLD_ALERT_BULB_SIDELIGHT      0x00E3
#define PSA_HIWORLD_ALERT_BULB_DIPPED         0x00E5
#define PSA_HIWORLD_ALERT_BULB_BRAKE          0x00E7
#define PSA_HIWORLD_ALERT_BULB_REVERSE        0x00E8
#define PSA_HIWORLD_ALERT_AIRBAG              0x00F0
#define PSA_HIWORLD_ALERT_SEATBELT_FL         0x012F
#define PSA_HIWORLD_ALERT_SEATBELT_FR         0x0130
#define PSA_HIWORLD_ALERT_IMMOBILIZER         0x01FA

typedef struct {
    uint8_t buffer[PSA_JOURNAL_PAYLOAD_BYTES];
    uint8_t bytes_rx;
    uint8_t expected_seq;
    bool    in_progress;
    uint8_t blocks_received;
} psa_journal_iso_tp_t;

void psa_journal_iso_tp_init(psa_journal_iso_tp_t *ctx);
uint16_t psa_can_alarm_id_to_hiworld_code(uint16_t can_alarm_id, uint8_t door_mask, uint8_t param);
uint8_t psa_can_alarm_id_get_severity(uint16_t can_alarm_id);
void psa_decode_alert_message_0x1a1(const uint8_t *data, uint8_t dlc, vehicle_alert_item_t *alert);
bool psa_process_journal_0x120(psa_journal_iso_tp_t *ctx, const uint8_t *data, uint8_t dlc,
                               vehicle_alert_item_t *out_items, uint8_t *out_count);

#ifdef __cplusplus
}
#endif

#endif /* PEUGEOT_407_H */

