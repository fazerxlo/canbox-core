#include "protocols/hu_protocol.h"
#include "protocols/hu_protocol_driver.h"
#include "protocols/hiworld_connection.h"
#include "protocols/hiworld_car_mapping.h"
#include "proto_hiworld.h"
#include "protocols/hiworld_psa_builders.h"
#include "core/can_router.h"
#include "core/can_sniffer.h"
#include "profiles/peugeot_407.h"
#include "profiles/psa_source_arbiter.h"
#include "hal/hal_uart.h"
#include "hal/hal_can.h"
#include "hal/hal_system.h"
#include "core/canbox_version.h"
#include <stdbool.h>
#include <string.h>

static hiworld_connection_ctx_t s_hw_conn_ctx;
static bool s_hiworld_initialized = false;
static uint8_t s_hiworld_hb_tick = 0;

static vehicle_alert_item_t s_cached_alerts[CANBOX_MAX_ACTIVE_ALERTS];
static uint8_t  s_cached_alert_count = 0;

static bool s_injection_gate_unlocked = false;
static uint32_t s_handshake_ms = 0;
static bool s_handshake_received = false;

static bool is_injection_allowed(void) {
    if (s_injection_gate_unlocked) {
        return true;
    }
    if (s_handshake_received && (hal_get_tick_ms() - s_handshake_ms >= 5000)) {
        s_injection_gate_unlocked = true;
        return true;
    }
    return false;
}

bool proto_hiworld_is_injection_unlocked(void) {
    return is_injection_allowed();
}

void proto_hiworld_set_injection_unlocked(bool unlocked) {
    s_injection_gate_unlocked = unlocked;
}

void proto_hiworld_set_handshake_ms(uint32_t ms) {
    s_handshake_ms = ms;
    s_handshake_received = true;
    s_injection_gate_unlocked = false;
}

static void hiworld_send_wheel_key(const vehicle_wheel_t *wheel);
static void hiworld_send_doors(const vehicle_doors_t *doors);
static void hiworld_send_climate(const vehicle_climate_t *climate);
static void hiworld_send_telemetry_state(const vehicle_state_t *state);
static void hiworld_send_tpms_discrete(const vehicle_tpms_t *tpms);
static void hiworld_send_tpms_numeric(const vehicle_tpms_t *tpms);
static void hiworld_send_trip_instant(const vehicle_trip_t *trip);
static void hiworld_send_trip1(const vehicle_trip_t *trip);
static void hiworld_send_trip2(const vehicle_trip_t *trip);
static void hiworld_send_radar(const vehicle_radar_t *radar);
static void hiworld_send_alerts_summary(const vehicle_alert_item_t *alerts, uint8_t count);
static void hiworld_send_audio_settings(const vehicle_audio_settings_t *audio);
static void hiworld_send_radio_state(const vehicle_radio_t *radio);
static void hiworld_send_radio_presets(const vehicle_radio_t *radio);
static void hiworld_send_radio_text(const char *text, uint8_t len);
static void hiworld_send_media_state(const vehicle_cdc_t *cdc);
static void hiworld_send_central_state1(const vehicle_config_t *config);
static void hiworld_send_central_state2(const vehicle_config_t *config, const vehicle_state_t *state);

static void handle_hiworld_query(uint8_t target_cmd) {
    if (target_cmd == 0x00) {
        can_router_trigger_full_state_push();
        return;
    }

    const vehicle_state_t *st = can_router_get_state();
    uint8_t tx_buf[64];

    switch (target_cmd) {
        case 0x11:
            if (st) hiworld_send_wheel_key(&st->wheel);
            break;
        case 0x12:
            if (st) hiworld_send_doors(&st->doors);
            break;
        case 0x13:
            if (st) hiworld_send_trip_instant(&st->trip);
            break;
        case 0x14:
            if (st) hiworld_send_trip1(&st->trip);
            break;
        case 0x15:
            if (st) hiworld_send_trip2(&st->trip);
            break;
        case 0x18:
            if (st) hiworld_send_tpms_discrete(&st->tpms);
            break;
        case 0x1A:
            if (st) {
                size_t len = build_hiworld_telemetry_1a(st, tx_buf, sizeof(tx_buf));
                if (len > 0) hal_uart_write(tx_buf, len);
            }
            break;
        case 0x31:
            if (st) hiworld_send_climate(&st->climate);
            break;
        case 0x41:
            if (st) hiworld_send_radar(&st->radar);
            break;
        case 0x42: {
            uint8_t payload[24] = {0};
            uint8_t count = s_cached_alert_count;
            const vehicle_alert_item_t *alerts = s_cached_alerts;
            if (st && st->alerts.active_count > 0) {
                count = st->alerts.active_count;
                alerts = st->alerts.active_items;
            }
            uint8_t hiworld_count = 0;
            for (uint8_t i = 0; i < count; i++) {
                if (alerts[i].alert_code != 0 && hiworld_count < 10) {
                    uint8_t offset = (uint8_t)(4 + (hiworld_count * 2));
                    payload[offset]     = (uint8_t)(alerts[i].alert_code >> 8);
                    payload[offset + 1] = (uint8_t)(alerts[i].alert_code & 0xFF);
                    hiworld_count++;
                }
            }
            payload[3] = hiworld_count;
            size_t len = proto_hiworld_serialize(HIWORLD_CMD_WARNING_INFO, payload, sizeof(payload),
                                                 tx_buf, sizeof(tx_buf));
            if (len > 0) {
                hal_uart_write(tx_buf, len);
            }
            break;
        }
        case 0x56:
            if (st) hiworld_send_audio_settings(&st->audio);
            break;
        case 0x66:
            if (st) hiworld_send_tpms_numeric(&st->tpms);
            break;
        case 0x71: {
            size_t len = hiworld_conn_build_frame(HIWORLD_CMD_FEATURE_ENABLE1, s_hw_conn_ctx.feat1, 2, tx_buf, sizeof(tx_buf));
            if (len > 0) hal_uart_write(tx_buf, len);
            break;
        }
        case 0x72: {
            size_t len = hiworld_conn_build_frame(HIWORLD_CMD_FEATURE_ENABLE2, s_hw_conn_ctx.feat2, 8, tx_buf, sizeof(tx_buf));
            if (len > 0) hal_uart_write(tx_buf, len);
            break;
        }
        case 0x76:
            if (st) hiworld_send_central_state1(&st->config);
            break;
        case 0x79:
            if (st) hiworld_send_central_state2(&st->config, st);
            break;
        case 0x84:
            hiworld_send_radio_state(st ? &st->media.radio : NULL);
            break;
        case 0x85:
            hiworld_send_radio_presets(st ? &st->media.radio : NULL);
            break;
        case 0x86:
            if (st && st->media.radio.radio_text_len > 0) {
                hiworld_send_radio_text(st->media.radio.radio_text, st->media.radio.radio_text_len);
            }
            break;
        case 0x97:
            if (st) hiworld_send_media_state(&st->media.cdc);
            break;
        case 0xC1: {
            static const uint8_t units[3] = { 0x28, 0x20, 0x00 };
            size_t len = proto_hiworld_serialize(HIWORLD_CMD_UNIT_INFO, units, 3, tx_buf, sizeof(tx_buf));
            if (len > 0) hal_uart_write(tx_buf, len);
            break;
        }
        case 0xEA:
            if (st && st->alerts.active_count > 0) {
                hiworld_send_alerts_summary(st->alerts.active_items, st->alerts.active_count);
            } else {
                hiworld_send_alerts_summary(NULL, 0);
            }
            break;
        case 0xEB:
            if (st) {
                size_t len = build_hiworld_telemetry_eb(st, tx_buf, sizeof(tx_buf));
                if (len > 0) hal_uart_write(tx_buf, len);
            }
            break;
        case 0xF0:
            hiworld_conn_send_version(&s_hw_conn_ctx);
            break;
        default:
            break;
    }
}

hiworld_connection_ctx_t *proto_hiworld_get_connection_ctx(void) {
    return &s_hw_conn_ctx;
}

static void on_can_config_callback(uint8_t car_model_id, uint32_t baud_rate) {
    (void)car_model_id;
    (void)baud_rate;
    /* CAN0 is initialized once at boot to 125 kbps for PSA CAN2004 Comfort bus safety.
     * Do NOT call hal_can_init(CAN_BAUD_125K) again on HU 0x24 handshakes or >4.5s
     * heartbeat gaps, avoiding mid-bus CAN0_RST / GPD_MFP glitches while active. */
}

static void on_hiworld_packet_received(const hiworld_packet_t *packet) {
    if (!packet) return;

    /* Acknowledge downlink command per Hiworld specification:
     * For every valid packet received with CmdID != 0xFE and CmdID != 0xFF,
     * the MCU returns an acknowledgment frame:
     * TX [0x5A, 0xA5, 0x01, 0xFF, RxCmdID, (RxCmdID - 1) & 0xFF]
     * Note: CAR_TYPE_SET (0x24) and VERSION_QUERY (0x30) are handled directly in hiworld_connection.c.
     */
    if (packet->cmd != 0xFE && packet->cmd != 0xFF &&
        packet->cmd != HIWORLD_CMD_CAR_TYPE_SET &&
        packet->cmd != HIWORLD_CMD_VERSION_QUERY) {
        uint8_t ack_payload[1] = { packet->cmd };
        uint8_t tx_ack[6];
        size_t ack_len = proto_hiworld_serialize(HIWORLD_CMD_HEARTBEAT, ack_payload, 1, tx_ack, sizeof(tx_ack));
        if (ack_len > 0) {
            hal_uart_write(tx_ack, ack_len);
        }
    }

    if (packet->cmd == HIWORLD_CMD_CAR_TYPE_SET) {
        /* Handled in hiworld_connection.c via two-mode architecture */
        s_handshake_received = true;
        s_handshake_ms = hal_get_tick_ms();
        s_injection_gate_unlocked = false;
    } else if (packet->cmd == HIWORLD_CMD_QUERY) { /* 0x6A */
        uint8_t target = (packet->payload_len >= 1) ? packet->payload[0] : 0x00;
        handle_hiworld_query(target);
    } else if (packet->cmd == HIWORLD_CMD_CONTROL_PANEL_KEY) { /* 0x21 */
        if (is_injection_allowed() && packet->payload_len >= 2) {
            psa_source_arbiter_handle_downlink_key(packet->payload[0], packet->payload[1]);
        }
    } else if (packet->cmd == HIWORLD_CMD_ECU_SETTING_SET) {
        /* ForwardEcuSetting:
         * 4-byte variant (standard Android QF/Hiworld APK):
         *   payload[0] = Active Page (1=Instant, 2=Trip1, 3=Trip2)
         *   payload[1] = Reset Target (0=None/Navigation only, 2=Trip1 Reset, 3=Trip2 Reset)
         *   payload[2] = 0x01 (Command validity)
         *   payload[3] = 0xFF (Parameter mask)
         * 2-byte variant:
         *   payload[0] = Trip Page (1=Trip1, 2=Trip2 / 2=Trip1, 3=Trip2)
         *   payload[1] = Action (0=None, 1=Reset)
         */
        if (packet->payload_len >= 4) {
            uint8_t reset_target = packet->payload[1];
            if (reset_target == 0x02) {
                /* Hiworld EcuInfoPage2 (Cmd 0x14) = Trip 1 */
                can_router_reset_trip(1);
            } else if (reset_target == 0x03) {
                /* Hiworld EcuInfoPage3 (Cmd 0x15) = Trip 2 */
                can_router_reset_trip(2);
            }
            /* reset_target == 0x00: tab navigation only, do NOT trigger reset */
        } else if (packet->payload_len >= 2) {
            uint8_t page = packet->payload[0];
            uint8_t action = packet->payload[1];
            if (action == 0x01) {
                if (page == 0x03) {
                    can_router_reset_trip(2);
                } else if (page == 0x01 || page == 0x02) {
                    can_router_reset_trip(1);
                }
            }
        }
    } else if (packet->cmd == HIWORLD_CMD_DIAGNOSTIC_QUERY) {
        /* Head Unit requested alert/diagnostic log refresh (forwardType 0x2F) */
        can_router_query_alert_journal();
    } else if (packet->cmd == 0x0F) {
        /* Head Unit resume query (forwardType 0x0F): immediate retransmit of radio telemetry */
        hu_protocol_send_radio_state(NULL);
        hu_protocol_send_radio_presets(NULL);
        hu_protocol_send_dsp_state(NULL);
        const vehicle_state_t *st = can_router_get_state();
        if (st && st->media.radio.source_mode >= 0x20) {
            hu_protocol_send_media_state(NULL);
            hu_protocol_send_cd_text(NULL);
        }
        psa_source_arbiter_trigger_station_list();
    } else if (packet->cmd == HIWORLD_CMD_DOWNLINK_RD4_CTRL) { /* 0xF1 */
        if (packet->payload_len >= 1) {
            uint8_t type  = packet->payload[0];
            uint8_t param = (packet->payload_len >= 2) ? packet->payload[1] : 0x00;
            psa_source_arbiter_handle_f1_cmd(type, param);
        }
    } else if (packet->cmd == HIWORLD_CMD_RADIO_CONTROL) { /* 0xA1 */
        /* When HU Tuner UI opens or volume/source updates occur, it sends 5A A5 03 A1 00 01 ...
         * to query/sync current radio state and preset list.
         * Only reply with 0x84/0x85 when RD4 is powered ON in Tuner mode (< 0x20);
         * replying while in CD/CDC/AUX or OFF causes a 0x84 <-> 0xA1 feedback loop. */
        if (packet->payload_len >= 2 && packet->payload[0] == 0x00 && packet->payload[1] == 0x01) {
            const vehicle_state_t *st = can_router_get_state();
            bool radio_active_tuner = (st == NULL || !st->media.radio.present) ||
                                      (st->media.radio.source_mode < 0x20 && st->media.radio.power_status != 0);
            if (!psa_source_arbiter_is_source_filtered() && radio_active_tuner) {
                hu_protocol_send_radio_state(NULL);
                hu_protocol_send_radio_presets(NULL);
            }
            /* Do NOT trigger rotary scroll on 0xA1; reserve that only for explicit 0x0F queries */
        }
    } else if (packet->cmd >= 0xA1 && packet->cmd <= 0xA4) {
        if (is_injection_allowed() && packet->payload_len >= 1) {
            if (packet->cmd == HIWORLD_CMD_TUNER_SET && packet->payload_len >= 4) {
                uint8_t preset = packet->payload[3];
                if (preset >= 1 && preset <= 6) {
                    psa_source_arbiter_handle_f1_cmd(0x07, preset);
                }
            } else if (packet->cmd == HIWORLD_CMD_CD_SET && packet->payload_len >= 1) {
                uint8_t action = packet->payload[0];
                if (action == 0x04) {
                    psa_source_arbiter_handle_f1_cmd(0x01, 0);
                } else if (action == 0x05) {
                    psa_source_arbiter_handle_f1_cmd(0x02, 0);
                }
            }
        }
    } else if ((packet->cmd == 0x11 || packet->cmd == 0x12) && packet->payload_len == 0) {
        /* Head Unit resume query forwardType(0x11)/0x12: immediate retransmit of CDC media state */
        hu_protocol_send_media_state(NULL);
        hu_protocol_send_cd_text(NULL);
    } else if (packet->cmd == HIWORLD_CMD_AUDIO_SOURCE) {
        if (packet->payload_len >= 2) {
            psa_source_arbiter_handle_hu_cmd(packet->payload[0], packet->payload[1]);
            if (packet->payload[0] == 0x03 && packet->payload[1] == 0x02) {
                const vehicle_state_t *st = can_router_get_state();
                if (st && st->media.cd_text.valid &&
                    (st->media.radio.source_mode == 0x20 ||
                     st->media.radio.source_mode == 0x30 ||
                     st->media.radio.source_mode == 0x31)) {
                    hu_protocol_send_cd_text(&st->media.cd_text);
                }
            }
        }
    } else if (packet->cmd == HIWORLD_CMD_CENTRAL_SETTING1 || /* 0x7B */
               packet->cmd == HIWORLD_CMD_CENTRAL_SETTING2 || /* 0x7D */
               packet->cmd == HIWORLD_CMD_AC_SETTING_SET)      /* 0x3B */
    {
        if (packet->cmd == HIWORLD_CMD_CENTRAL_SETTING2 &&
            packet->payload_len >= 2 && packet->payload[0] == 0x25 && packet->payload[1] == 0x01) {
            s_injection_gate_unlocked = true;
        }
        if (packet->payload_len >= 2) {
            uint8_t setting_id = packet->payload[0];
            uint8_t val        = packet->payload[1];
            can_router_set_car_config(packet->cmd, setting_id, val);
        }
    } else if (packet->cmd == HIWORLD_CMD_UPGRADE_TRIGGER) {
        /* Head Unit / flasher requested firmware update (5A A5 02 E0 00 00 E1 or 5A A5 03 E0 00 00 00 E2) */
        if ((packet->payload_len == 2 || packet->payload_len == 3) &&
            packet->payload[0] == 0x00 && packet->payload[1] == 0x00) {
#if defined(PLATFORM_NUC131) && defined(APP_BASE_OFFSET)
            /* Write persistent magic token to reserved SRAM (0x20000000..0x200000FF) */
            *(volatile uint32_t *)0x20000000 = 0x55AA55AAUL;
            /* Reboot into bootloader */
            hal_system_reboot();
#endif
        }
    } else if (packet->cmd == HIWORLD_CMD_SNIFFER_CONTROL) { /* 0xD0 */
        uint8_t mode = (packet->payload_len >= 1) ? packet->payload[0] : 0x01;
        uint8_t duration_s = (packet->payload_len >= 2) ? packet->payload[1] : SNIFFER_MAX_DURATION_S;
        if (duration_s == 0 || duration_s > SNIFFER_MAX_DURATION_S) {
            duration_s = SNIFFER_MAX_DURATION_S;
        }
        uint32_t now_ms = hal_get_tick_ms();
        if (mode == 0x00) {
            can_sniffer_stop(now_ms);
        } else {
            can_sniffer_start(mode, duration_s, now_ms);
        }
    }
}

static void uart_tx_adapter(const uint8_t *buf, size_t len) {
    hal_uart_write(buf, len);
}

static void ensure_hiworld_initialized(void) {
    if (!s_hiworld_initialized) {
        proto_hiworld_init(on_hiworld_packet_received);
        hiworld_conn_init(&s_hw_conn_ctx, canbox_get_version(), uart_tx_adapter, on_can_config_callback);
        s_hiworld_hb_tick = 0;
        s_hiworld_initialized = true;
    }
}

static void hiworld_init(void) {
    proto_hiworld_init(on_hiworld_packet_received);
    hiworld_conn_init(&s_hw_conn_ctx, canbox_get_version(), uart_tx_adapter, on_can_config_callback);
    s_hiworld_hb_tick = 0;
    s_injection_gate_unlocked = false;
    s_handshake_received = false;
    s_handshake_ms = 0;
    s_hiworld_initialized = true;
}

static void hiworld_feed_byte(uint8_t byte) {
    ensure_hiworld_initialized();
    hiworld_conn_process_rx_byte(&s_hw_conn_ctx, byte);
    proto_hiworld_feed_byte(byte);
}

static uint8_t map_wheel_key_to_hiworld(wheel_key_t key) {
    switch (key) {
        case WHEEL_KEY_VOL_UP:       return 0x01;
        case WHEEL_KEY_VOL_DOWN:     return 0x02;
        case WHEEL_KEY_MUTE:         return 0x03;
        case WHEEL_KEY_NEXT:         return 0x08;
        case WHEEL_KEY_PREV:         return 0x09;
        case WHEEL_KEY_SRC:          return 0x0B;
        case WHEEL_KEY_SCROLL_UP:    return 0x12;
        case WHEEL_KEY_SCROLL_DOWN:  return 0x11;
        case WHEEL_KEY_PHONE_ACCEPT: return 0x05;
        case WHEEL_KEY_PHONE_REJECT: return 0x06;
        case WHEEL_KEY_VOICE:        return 0x04;
        case WHEEL_KEY_TRIP:         return 0x14;
        case WHEEL_KEY_STALK_LEFT:   return 0x40;
        default:                     return 0x00;
    }
}

static void hiworld_send_wheel_key(const vehicle_wheel_t *wheel) {
    uint8_t hw_key_code = map_wheel_key_to_hiworld(wheel->active_key);
    const vehicle_state_t *st = can_router_get_state();
    int16_t angle_deg = st ? st->steering_angle_deg : 0;
    uint16_t u_angle = (uint16_t)(int16_t)(-angle_deg);

    /* Hiworld Key Payload (Cmd 0x11, 10 bytes as captured from real PSA Hiworld Canbox):
     * [0x23, 0x00, KeyCode, PressState, 0x00, 0x0A, AngleHi, AngleLo, 0x5E, 0x22]
     * When released: KeyCode = 0x00, PressState = 0x00
     */
    uint8_t payload[10] = {
        0x23,
        0x00,
        (wheel->press_state != 0) ? hw_key_code : 0x00,
        (wheel->press_state != 0) ? 0x01 : 0x00,
        0x00,
        0x0A,
        (uint8_t)(u_angle >> 8),
        (uint8_t)(u_angle & 0xFF),
        0x5E,
        0x22
    };

    uint8_t tx_buf[20];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_CAR_BASE_INFO, payload, sizeof(payload), 
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_panel_key(const vehicle_panel_key_t *panel_key) {
    if (!panel_key) return;

    /* Hiworld Fascia / Console Key Payload (Cmd 0x21):
     * 2 bytes payload: [KeyID, PressState (1 = pressed, 0 = released)]
     * When released, KeyID is 0x00, PressState is 0x00.
     */
    uint8_t payload[2];
    payload[0] = (panel_key->press_state != 0) ? panel_key->key_code : 0x00;
    payload[1] = panel_key->press_state ? 0x01 : 0x00;

    uint8_t tx_buf[16];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_CONTROL_PANEL_KEY, payload, sizeof(payload),
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_doors(const vehicle_doors_t *doors) {
    /* Hiworld Door Status (Cmd 0x12): 10 payload bytes as captured from real PSA Hiworld Canbox
     * Byte 0: 0x00
     * Byte 1: 0x04
     * Byte 2: bit7: Driver (0x80), bit6: Pass (0x40), bit5: RL (0x20), bit4: RR (0x10), bit3: Trunk (0x08), bit2: Hood/Active (0x04)
     * Byte 3..8: 0x00
     * Byte 9: 0x03
     */
    uint8_t b2 = 0x04;
    if (doors->door_driver)     b2 |= 0x80;
    if (doors->door_passenger)  b2 |= 0x40;
    if (doors->door_rear_left)  b2 |= 0x20;
    if (doors->door_rear_right) b2 |= 0x10;
    if (doors->trunk)           b2 |= 0x08;
    if (doors->hood)            b2 |= 0x04;

    uint8_t payload[10] = { 0x00, 0x04, b2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03 };
    uint8_t tx_buf[20];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_DOOR_WINDOW_STATE, payload, sizeof(payload), 
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_telemetry(uint16_t speed, uint16_t rpm, int16_t angle) {
    (void)speed;
    (void)rpm;
    (void)angle;
}

static void hiworld_send_telemetry_state(const vehicle_state_t *state) {
    if (!state) return;

    uint8_t tx_buf[24];
    size_t len = build_hiworld_telemetry_1a(state, tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }

    size_t len_eb = build_hiworld_telemetry_eb(state, tx_buf, sizeof(tx_buf));
    if (len_eb > 0) {
        hal_uart_write(tx_buf, len_eb);
    }
}

static void hiworld_send_steering_angle(int16_t angle_deg) {
    /* Hiworld Base Info (Cmd 0x11) steering angle: whole degrees, polarity inverted
     * relative to PSA CAN (PSA +Left -> Hiworld negative), Big-Endian at Bytes 6..7.
     * Preserve any concurrently held wheel key in Bytes 2..3. */
    const vehicle_state_t *st = can_router_get_state();
    uint8_t key_code = 0x00;
    uint8_t press_state = 0x00;
    if (st && st->wheel.press_state != 0) {
        key_code = map_wheel_key_to_hiworld(st->wheel.active_key);
        press_state = 0x01;
    }

    uint16_t u_angle = (uint16_t)(int16_t)(-angle_deg);
    uint8_t payload[10] = {
        0x27, 0x00, key_code, press_state, 0x00, 0x00,
        (uint8_t)(u_angle >> 8),
        (uint8_t)(u_angle & 0xFF),
        0x5E, 0x22
    };

    uint8_t tx_buf[20];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_CAR_BASE_INFO, payload, sizeof(payload),
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_heartbeat(void) {
    /* Throttle keep-alive heartbeat (0xFF) from 10 Hz to 1 Hz (every 10 * 100ms ticks = 1000ms) */
    if (++s_hiworld_hb_tick < 10) {
        return;
    }
    s_hiworld_hb_tick = 0;

    static const uint8_t hb[1] = { 0x01 };
    uint8_t tx_buf[8];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_HEARTBEAT, hb, sizeof(hb), tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_climate(const vehicle_climate_t *climate) {
    if (!climate) return;

    uint8_t payload[12] = {0};
    
    if (climate->power_on)         payload[0] |= 0x40;
    if (climate->ac_max)           payload[0] |= 0x20;
    if (climate->dual_mode)        payload[0] |= 0x04; // Hiworld Dual mode is Bit 2 (0x04)
    if (climate->auto_mode)        payload[0] |= 0x08;
    if (climate->ac_on)            payload[0] |= 0x01;

    payload[1] = 0x00;
    if (climate->recirculate) {
        payload[1] |= 0x10;
    } else if (climate->aqs_auto) {
        payload[1] |= 0x08;
    }

    if (climate->rear_defrost)      payload[2] |= 0x20;
    if (climate->front_max_defrost) payload[2] |= 0x10;

    payload[3] = 0x03; // Auto blower intensity level (matches OEM Canbox)
    payload[4] = (uint8_t)(((climate->pass_wind_mode & 0x0F) << 4) | (climate->driver_wind_mode & 0x0F));
    payload[5] = climate->fan_speed;
    payload[6] = climate->temp_driver;
    payload[7] = climate->temp_passenger;

    payload[8] = 0x00;
    payload[9] = 0x00;
    payload[10] = 0x00;
    payload[11] = (climate->outdoor_temp_raw != 0) ? climate->outdoor_temp_raw : 0xFF;

    uint8_t tx_buf[20];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_CAR_AC_STATE, payload, sizeof(payload), 
                                         tx_buf, sizeof(tx_buf));
    if (len == 17) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_tpms_numeric(const vehicle_tpms_t *tpms) {
    if (!tpms || !tpms->valid) return;

    /* Hiworld Numeric TPMS (Cmd 0x66): Mode(0x01), FL, FR, RL, RR, Unit(0x00=Bar) */
    uint8_t num_payload[6];
    num_payload[0] = 0x01; /* Live mode */
    num_payload[1] = tpms->pressure_bar_deci[0]; /* FL */
    num_payload[2] = tpms->pressure_bar_deci[1]; /* FR */
    num_payload[3] = tpms->pressure_bar_deci[2]; /* RL */
    num_payload[4] = tpms->pressure_bar_deci[3]; /* RR */
    num_payload[5] = 0x00; /* Bar */

    uint8_t tx_buf[16];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_TPMS_NUMERIC, num_payload, sizeof(num_payload),
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_tpms_discrete(const vehicle_tpms_t *tpms) {
    if (!tpms || !tpms->valid) return;

    /* Hiworld Discrete TPMS Alarm (Cmd 0x18): FL, FR, RL, RR alarm states */
    uint8_t disc_payload[4];
    disc_payload[0] = tpms->alarm_state[0]; /* FL */
    disc_payload[1] = tpms->alarm_state[1]; /* FR */
    disc_payload[2] = tpms->alarm_state[2]; /* RL */
    disc_payload[3] = tpms->alarm_state[3]; /* RR */

    uint8_t tx_buf[16];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_TPMS_DISCRETE, disc_payload, sizeof(disc_payload),
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_tpms(const vehicle_tpms_t *tpms) {
    hiworld_send_tpms_numeric(tpms);
    hiworld_send_tpms_discrete(tpms);
}

static void hiworld_send_trip_instant(const vehicle_trip_t *trip) {
    if (!trip || !trip->instant_valid) return;

    /* Hiworld Instantaneous Telemetry (Cmd 0x13): 10 payload bytes as captured from real PSA Hiworld Canbox
     * Byte 0..1: Instantaneous Fuel Consumption (0.1 L/100km, Big-Endian)
     * Byte 2..3: Range / DTE (km, Big-Endian)
     * Byte 4..5: Target Mileage / Remaining Destination Distance (Big-Endian)
     * Byte 6..9: Reserved / Padding (0x00)
     */
    uint8_t payload[10] = {0};
    payload[0] = (uint8_t)(trip->instant_fuel_deci >> 8);
    payload[1] = (uint8_t)(trip->instant_fuel_deci & 0xFF);
    payload[2] = (uint8_t)(trip->range_km >> 8);
    payload[3] = (uint8_t)(trip->range_km & 0xFF);
    payload[4] = (uint8_t)(trip->dest_dist_km >> 8);
    payload[5] = (uint8_t)(trip->dest_dist_km & 0xFF);

    uint8_t tx_buf[20];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_ECU_P0, payload, sizeof(payload),
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_trip1(const vehicle_trip_t *trip) {
    if (!trip || !trip->trip1_valid) return;

    /* Hiworld Trip 1 Telemetry (Cmd 0x14): 10 payload bytes
     * Byte 0..1: Average Fuel Consumption (0.1 L/100km, Big-Endian)
     * Byte 2: Reserved (0x00)
     * Byte 3: Average Speed (km/h)
     * Byte 4..5: Distance Traveled (km, Big-Endian)
     * Byte 6..9: Reserved / Padding (0x00 0x00 0x00 0x00)
     */
    uint8_t payload[10];
    payload[0] = (uint8_t)(trip->trip1_avg_fuel >> 8);
    payload[1] = (uint8_t)(trip->trip1_avg_fuel & 0xFF);
    payload[2] = 0x00;
    payload[3] = trip->trip1_avg_speed;
    payload[4] = (uint8_t)(trip->trip1_distance_km >> 8);
    payload[5] = (uint8_t)(trip->trip1_distance_km & 0xFF);
    payload[6] = 0x00;
    payload[7] = 0x00;
    payload[8] = 0x00;
    payload[9] = 0x00;

    uint8_t tx_buf[16];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_ECU_P1, payload, sizeof(payload),
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_trip2(const vehicle_trip_t *trip) {
    if (!trip || !trip->trip2_valid) return;

    /* Hiworld Trip 2 Telemetry (Cmd 0x15): 10 payload bytes
     * Byte 0..1: Average Fuel Consumption (0.1 L/100km, Big-Endian)
     * Byte 2: Reserved (0x00)
     * Byte 3: Average Speed (km/h)
     * Byte 4..5: Distance Traveled (km, Big-Endian)
     * Byte 6..9: Reserved / Padding (0x00 0x00 0x00 0x00)
     */
    uint8_t payload[10];
    payload[0] = (uint8_t)(trip->trip2_avg_fuel >> 8);
    payload[1] = (uint8_t)(trip->trip2_avg_fuel & 0xFF);
    payload[2] = 0x00;
    payload[3] = trip->trip2_avg_speed;
    payload[4] = (uint8_t)(trip->trip2_distance_km >> 8);
    payload[5] = (uint8_t)(trip->trip2_distance_km & 0xFF);
    payload[6] = 0x00;
    payload[7] = 0x00;
    payload[8] = 0x00;
    payload[9] = 0x00;

    uint8_t tx_buf[16];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_ECU_P2, payload, sizeof(payload),
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_radar(const vehicle_radar_t *radar) {
    uint8_t payload[12];
    if (radar && radar->valid) {
        payload[0] = radar->rear_left_outer;
        payload[1] = radar->rear_left_center;
        payload[2] = radar->rear_right_center;
        payload[3] = radar->rear_right_outer;
        payload[4] = radar->front_left_outer;
        payload[5] = radar->front_left_center;
        payload[6] = radar->front_right_center;
        payload[7] = radar->front_right_outer;
    } else {
        memset(payload, 0xFF, 8);
    }
    payload[8] = 0x01; /* Radar active / enabled flag */
    payload[9] = 0x00; /* Reserved */
    payload[10] = 0x3F; /* 6-sensor config mask */
    payload[11] = 0x05; /* Distance scale / max zone steps */

    uint8_t tx_buf[20];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_CAR_RADAR_STATE, payload, sizeof(payload),
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_alert_single(const vehicle_alert_item_t *alert) {
    if (!alert) return;

#if (HIWORLD_ENABLE_ALERT_0X42 != 0)
    /* 1. Original backward-compatible Hiworld alert (if mapped and enabled) */
    if (alert->alert_code != 0) {
        uint8_t payload[2];
        payload[0] = (uint8_t)(alert->alert_code >> 8);
        payload[1] = (uint8_t)(alert->alert_code & 0xFF);

        uint8_t tx_buf[16];
        size_t len = proto_hiworld_serialize(HIWORLD_CMD_WARNING_INFO, payload, sizeof(payload),
                                             tx_buf, sizeof(tx_buf));
        if (len > 0) {
            hal_uart_write(tx_buf, len);
        }
    }
#endif

#if (HIWORLD_ENABLE_ALERT_0XEA != 0)
    /* 2. New extended CAN alert (Cmd 0xEA) */
    uint8_t ext_payload[5];
    ext_payload[0] = (uint8_t)(alert->can_alarm_id >> 8);
    ext_payload[1] = (uint8_t)(alert->can_alarm_id & 0xFF);
    ext_payload[2] = alert->is_active
        ? (uint8_t)(0xC0 | ((alert->severity & 0x03) << 4) | (alert->chime_id & 0x0F))
        : (alert->display_req ? 0x40 : 0x00);
    ext_payload[3] = alert->door_mask;
    ext_payload[4] = alert->param_detail;

    uint8_t ext_tx_buf[16];
    size_t ext_len = proto_hiworld_serialize(HIWORLD_CMD_EXTENDED_ALERT, ext_payload, sizeof(ext_payload),
                                         ext_tx_buf, sizeof(ext_tx_buf));
    if (ext_len > 0) {
        hal_uart_write(ext_tx_buf, ext_len);
    }
#endif
}

static void hiworld_send_alerts_summary(const vehicle_alert_item_t *alerts, uint8_t count) {
    if (alerts != NULL) {
        if (count > CANBOX_MAX_ACTIVE_ALERTS) {
            count = CANBOX_MAX_ACTIVE_ALERTS;
        }
        s_cached_alert_count = count;
        if (count > 0) {
            memcpy(s_cached_alerts, alerts, count * sizeof(vehicle_alert_item_t));
        }
    } else {
        /* Retransmit cached summary */
        count = s_cached_alert_count;
        alerts = s_cached_alerts;
    }

#if (HIWORLD_ENABLE_ALERT_0X42 != 0)
    /* 1. Original backward-compatible Hiworld alert journal (if enabled) */
    uint8_t payload[24] = {0};
    /* D0..D2: Reserved = 0x00 */
    /* D3: mNumber = count */
    uint8_t hiworld_count = 0;
    for (uint8_t i = 0; i < count; i++) {
        if (alerts[i].alert_code != 0 && hiworld_count < 10) {
            uint8_t offset = (uint8_t)(4 + (hiworld_count * 2));
            payload[offset]     = (uint8_t)(alerts[i].alert_code >> 8);
            payload[offset + 1] = (uint8_t)(alerts[i].alert_code & 0xFF);
            hiworld_count++;
        }
    }
    payload[3] = hiworld_count;

    uint8_t tx_buf[36];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_WARNING_INFO, payload, sizeof(payload),
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
#endif

#if (HIWORLD_ENABLE_ALERT_0XEA != 0)
    /* 2. New extended CAN alert journal (Cmd 0xEA) */
    uint8_t ext_payload[54] = {0};
    ext_payload[3] = count;
    for (uint8_t i = 0; i < count; i++) {
        uint8_t offset = 4 + (i * 5);
        ext_payload[offset] = (uint8_t)(alerts[i].can_alarm_id >> 8);
        ext_payload[offset + 1] = (uint8_t)(alerts[i].can_alarm_id & 0xFF);
        ext_payload[offset + 2] = (uint8_t)(0xC0 | ((alerts[i].severity & 0x03) << 4) | (alerts[i].chime_id & 0x0F));
        ext_payload[offset + 3] = alerts[i].door_mask;
        ext_payload[offset + 4] = alerts[i].param_detail;
    }

    uint8_t ext_tx_buf[70];
    size_t ext_len = proto_hiworld_serialize(HIWORLD_CMD_EXTENDED_ALERT, ext_payload, 4 + (count * 5),
                                         ext_tx_buf, sizeof(ext_tx_buf));
    if (ext_len > 0) {
        hal_uart_write(ext_tx_buf, ext_len);
    }
#endif
}

static void hiworld_send_audio_settings(const vehicle_audio_settings_t *audio) {
    if (!audio) {
        const vehicle_state_t *st = can_router_get_state();
        if (st != NULL) {
            audio = &st->audio;
        } else {
            return;
        }
    }
    ensure_hiworld_initialized();

    /* Hiworld Audio/DSP Settings (Cmd 0x56): 8 payload bytes
     * Byte 0: (is_muted ? 0x80 : 0x00) | (active_mode & 0x0F)
     * Byte 1: Bass (0..18, 9 = Center)
     * Byte 2: Treble (0..18, 9 = Center)
     * Byte 3: Balance (0..18, 9 = Center)
     * Byte 4: Fader (0..18, 9 = Center)
     * Byte 5: EQ Preset Profile (0=None, 1=Classical, 2=Jazz-Blues, 3=Pop-Rock, 4=Vocals, 5=Techno)
     * Byte 6: Flags: Bit 4 (0x10): Loudness (1=ON, 0=OFF); Bit 0 (0x01): Speed-Dependent Volume (1=ON, 0=OFF)
     * Byte 7: Master Volume (0..30)
     */
    uint8_t payload[8];
    payload[0] = (uint8_t)((audio->is_muted ? 0x80 : 0x00) | (audio->active_mode & 0x0F));
    payload[1] = audio->bass;
    payload[2] = audio->treble;
    payload[3] = audio->balance;
    payload[4] = audio->fader;
    payload[5] = audio->eq_preset;
    payload[6] = (uint8_t)((audio->loudness ? 0x10 : 0x00) | (audio->speed_volume ? 0x01 : 0x00));
    payload[7] = audio->master_volume;

    uint8_t tx_buf[16];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_AUDIO_SETTINGS, payload, sizeof(payload),
                                         tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static vehicle_radio_t   s_cached_radio_state;
static vehicle_cdc_t     s_cached_cdc_state;
static vehicle_cd_text_t s_cached_cd_text;
static bool              s_cached_radio_valid = false;
static bool              s_cached_cdc_valid = false;
static bool              s_cached_cd_text_valid = false;

static void hiworld_send_radio_state(const vehicle_radio_t *radio) {
    if (radio != NULL) {
        s_cached_radio_state = *radio;
        s_cached_radio_valid = true;
    } else {
        if (!s_cached_radio_valid) {
            const vehicle_state_t *st = can_router_get_state();
            if (st != NULL) {
                s_cached_radio_state = st->media.radio;
            } else {
                memset(&s_cached_radio_state, 0, sizeof(s_cached_radio_state));
            }
            s_cached_radio_valid = true;
        }
        radio = &s_cached_radio_state;
    }

    uint8_t payload[14];
    memset(payload, 0, sizeof(payload));

    if (radio->source_mode >= 0x20) {
        if (radio->source_mode == 0x30) {
            payload[0] = 0x20; /* Internal CD */
        } else {
            payload[0] = radio->source_mode;
        }
    } else {
        payload[0] = radio->band;
    }

    if (radio->source_mode < 0x20 && radio->power_status != 0) {
        payload[1] = (uint8_t)(radio->freq_0_1mhz & 0xFF);
        payload[2] = (uint8_t)((radio->freq_0_1mhz >> 8) & 0xFF);
        payload[3] = radio->preset_slot;
        payload[4] = radio->indicators;
    } else {
        payload[1] = 0x00;
        payload[2] = 0x00;
        payload[3] = 0x00;
        payload[4] = 0x00;
    }

    payload[5] = radio->power_status;

    for (size_t i = 0; i < 8; i++) {
        payload[6 + i] = (radio->source_mode < 0x20 && radio->station_name[i] != '\0') ? (uint8_t)radio->station_name[i] : (uint8_t)' ';
    }

    uint8_t tx_buf[24];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_CAR_RADIO_STATE, payload, sizeof(payload), tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_radio_text(const char *text, uint8_t len) {
    if (!text || len == 0) return;
    /* Do not emit radio text frames if audio source is not radio */
    if (s_cached_radio_valid && (s_cached_radio_state.source_mode >= 0x20 || s_cached_radio_state.power_status == 0)) {
        return;
    }
    if (len > PSA_RD4_MAX_RADIO_TEXT_LEN) len = PSA_RD4_MAX_RADIO_TEXT_LEN;

    uint8_t tx_buf[80];
    size_t tx_len = proto_hiworld_serialize(HIWORLD_CMD_RADIO_TEXT, (const uint8_t *)text, len, tx_buf, sizeof(tx_buf));
    if (tx_len > 0) {
        hal_uart_write(tx_buf, tx_len);
    }
}

static void hiworld_send_media_state(const vehicle_cdc_t *cdc) {
    if (cdc != NULL) {
        s_cached_cdc_state = *cdc;
        s_cached_cdc_valid = true;
    } else {
        if (!s_cached_cdc_valid) {
            const vehicle_state_t *st = can_router_get_state();
            if (st != NULL) {
                s_cached_cdc_state = st->media.cdc;
                s_cached_cdc_valid = true;
            } else {
                return;
            }
        }
        cdc = &s_cached_cdc_state;
    }

    uint8_t payload[11];
    payload[0]  = cdc->active_disc & 0x0F;
    payload[1]  = cdc->discs_loaded_mask & 0x3F;
    payload[2]  = cdc->disc_format & 0x3F;
    /* Track Number uint16_le (Data[3..4]) */
    payload[3]  = (uint8_t)(cdc->track_num & 0xFF);
    payload[4]  = (uint8_t)((cdc->track_num >> 8) & 0xFF);
    payload[5]  = cdc->elapsed_min;
    payload[6]  = cdc->elapsed_sec;
    payload[7]  = cdc->play_modes;
    payload[8]  = cdc->play_status;
    /* Total Tracks uint16_le (Data[9..10]) */
    payload[9]  = (uint8_t)(cdc->total_tracks & 0xFF);
    payload[10] = (uint8_t)((cdc->total_tracks >> 8) & 0xFF);

    uint8_t tx_buf[20];
    size_t len = proto_hiworld_serialize(HIWORLD_CMD_CAR_MEDIA_STATE, payload, sizeof(payload), tx_buf, sizeof(tx_buf));
    if (len > 0) {
        hal_uart_write(tx_buf, len);
    }
}

static void hiworld_send_cd_text(const vehicle_cd_text_t *cd_text) {
    if (cd_text != NULL) {
        if (!cd_text->valid) return;
        s_cached_cd_text = *cd_text;
        s_cached_cd_text_valid = true;
    } else {
        if (!s_cached_cd_text_valid) {
            const vehicle_state_t *st = can_router_get_state();
            if (st != NULL && st->media.cd_text.valid) {
                s_cached_cd_text = st->media.cd_text;
                s_cached_cd_text_valid = true;
            } else {
                return;
            }
        }
        cd_text = &s_cached_cd_text;
    }

    uint8_t tx_buf[64];
    size_t tx_len = build_hiworld_cd_text(cd_text, tx_buf, sizeof(tx_buf));
    if (tx_len > 0) {
        hal_uart_write(tx_buf, tx_len);
    }
}

static void hiworld_send_cd_list(const vehicle_cd_list_t *cd_list) {
    if (!cd_list || !cd_list->valid) return;

    uint8_t tx_buf[64];
    for (uint8_t row = 0; row < PSA_RD4_CD_LIST_ROWS; row++) {
        size_t tx_len = build_hiworld_cd_list_row(cd_list, row, tx_buf, sizeof(tx_buf));
        if (tx_len > 0) {
            hal_uart_write(tx_buf, tx_len);
        }
    }
}

static void hiworld_send_radio_presets(const vehicle_radio_t *radio) {
    if (radio == NULL) {
        if (!s_cached_radio_valid) return;
        radio = &s_cached_radio_state;
    }

    /* Do not emit radio preset frames if audio source is not radio (e.g. AUX, CD, or Off) */
    if (radio->source_mode >= 0x20 || radio->power_status == 0) {
        return;
    }

    /* Check if any preset name is set; if so send extended names frame (49B), else freqs (13B) */
    bool has_names = false;
    for (size_t i = 0; i < 6; i++) {
        if (radio->preset_names[i][0] != '\0' && radio->preset_names[i][0] != ' ') {
            has_names = true;
            break;
        }
    }

    uint8_t tx_buf[64];
    size_t tx_len = 0;
    if (has_names) {
        tx_len = build_hiworld_radio_preset_names(radio, tx_buf, sizeof(tx_buf));
    } else {
        tx_len = build_hiworld_radio_preset_freqs(radio, tx_buf, sizeof(tx_buf));
    }

    if (tx_len > 0) {
        hal_uart_write(tx_buf, tx_len);
    }
}

static void hiworld_send_feature_enables(const uint8_t *feat1, const uint8_t *feat2) {
    if (!feat1 || !feat2) return;
    hiworld_conn_set_feature_enables(&s_hw_conn_ctx, feat1, feat2);

    uint8_t tx_buf[16];
    size_t len1 = hiworld_conn_build_frame(HIWORLD_CMD_FEATURE_ENABLE1, feat1, 2, tx_buf, sizeof(tx_buf));
    if (len1 > 0) {
        hal_uart_write(tx_buf, len1);
    }
    size_t len2 = hiworld_conn_build_frame(HIWORLD_CMD_FEATURE_ENABLE2, feat2, 8, tx_buf, sizeof(tx_buf));
    if (len2 > 0) {
        hal_uart_write(tx_buf, len2);
    }
}

static void hiworld_send_central_state1(const vehicle_config_t *config) {
    if (!config) return;
    uint8_t tx_buf[16];
    size_t tx_len = build_hiworld_central_state1(config, tx_buf, sizeof(tx_buf));
    if (tx_len > 0) {
        hal_uart_write(tx_buf, tx_len);
    }
}

static void hiworld_send_central_state2(const vehicle_config_t *config, const vehicle_state_t *state) {
    if (!config) return;
    uint8_t tx_buf[16];
    size_t tx_len = build_hiworld_central_state2(config, state, tx_buf, sizeof(tx_buf));
    if (tx_len > 0) {
        hal_uart_write(tx_buf, tx_len);
    }
}

static void hiworld_send_sniffer_packet(uint8_t subtype, const uint8_t *payload, size_t len) {
    uint8_t tx_payload[64];
    if (len + 1 > sizeof(tx_payload)) {
        return;
    }
    tx_payload[0] = subtype;
    if (len > 0 && payload != NULL) {
        memcpy(&tx_payload[1], payload, len);
    }
    uint8_t tx_frame[70];
    size_t frame_len = proto_hiworld_serialize(HIWORLD_CMD_SNIFFER_DATA, tx_payload, (uint8_t)(len + 1), tx_frame, sizeof(tx_frame));
    if (frame_len > 0) {
        hal_uart_write(tx_frame, frame_len);
    }
}

const hu_protocol_driver_t g_hu_protocol_hiworld = {
    .id = HU_PROTOCOL_HIWORLD,
    .name = "Hiworld",
    .init = hiworld_init,
    .feed_byte = hiworld_feed_byte,
    .send_wheel_key = hiworld_send_wheel_key,
    .send_panel_key = hiworld_send_panel_key,
    .send_doors = hiworld_send_doors,
    .send_climate = hiworld_send_climate,
    .send_telemetry = hiworld_send_telemetry,
    .send_telemetry_state = hiworld_send_telemetry_state,
    .send_tpms = hiworld_send_tpms,
    .send_tpms_numeric = hiworld_send_tpms_numeric,
    .send_tpms_discrete = hiworld_send_tpms_discrete,
    .send_trip_instant = hiworld_send_trip_instant,
    .send_trip1 = hiworld_send_trip1,
    .send_trip2 = hiworld_send_trip2,
    .send_radar = hiworld_send_radar,
    .send_reverse = NULL,
    .send_steering_angle = hiworld_send_steering_angle,
    .send_alert_single = hiworld_send_alert_single,
    .send_alerts_summary = hiworld_send_alerts_summary,
    .send_audio_settings = hiworld_send_audio_settings,
    .send_radio_state = hiworld_send_radio_state,
    .send_radio_text = hiworld_send_radio_text,
    .send_radio_presets = hiworld_send_radio_presets,
    .send_media_state = hiworld_send_media_state,
    .send_cd_text = hiworld_send_cd_text,
    .send_cd_list = hiworld_send_cd_list,
    .send_feature_enables = hiworld_send_feature_enables,
    .send_central_state1 = hiworld_send_central_state1,
    .send_central_state2 = hiworld_send_central_state2,
    .send_sniffer_packet = hiworld_send_sniffer_packet,
    .send_heartbeat = hiworld_send_heartbeat,
};
