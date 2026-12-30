#include "core/canbox_config.h"
typedef int canbox_unused_tu_t;

#if CANBOX_HAS_PROFILE_PSA

#include "profiles/peugeot_407.h"
#include "core/can_router.h"
#include "hal/hal_can.h"
#include "hal/hal_system.h"
#include <string.h>

static uint8_t  s_cached_0x361_raw[6] = { 0x01, 0x01, 0x91, 0x40, 0x30, 0x10 };
static bool     s_cached_0x361_valid  = false;

/* BSI actual confirmed Profile 1 status */
static uint8_t  s_bsi_profile1_raw[8]    = { 0x01, 0x03, 0xB1, 0x40, 0x00, 0xD0, 0x00, 0x10 };
static bool     s_bsi_profile1_valid     = false;

/* Active 0x15B demand state (virtual MDF): cold-boot sentinel until first valid 0x260 Profile 1 */
static const uint8_t s_cold_boot_15b_raw[8] = { 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
static uint8_t  s_desired_15b_raw[8]     = { 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
#define PSA_DOWNLINK_PENDING_TICKS 50U /* 100ms ticks: 50 ticks = 5.0s (covers 3.46s selective_unlock commit) */
static uint8_t  s_downlink_pending_ticks = 0;
static uint32_t s_last_mdf_seen_ms       = 0;

static uint8_t s_mdf_trip_page_mask        = PSA_MDF_TRIP_PAGE_IDLE; /* Default: Idle / Closed (0x08) */
static uint8_t s_last_viewed_trip          = PSA_MDF_TRIP_PAGE_IDLE; /* Remembers last viewed trip page across timeouts */
static uint8_t s_mdf_trip_reset_mask       = 0x00; /* 0x80=Reset Trip1, 0x40=Reset Trip2 */
static uint8_t s_mdf_reset_ticks           = 0;
static uint8_t s_mdf_trip_inactivity_ticks = 0;    /* 7-second inactivity timeout (70 ticks of 100ms) */
static uint8_t s_periodic_500ms_ticks      = 0;
static uint8_t s_periodic_1000ms_ticks     = 0;
static uint8_t s_mdf_3f6_counter           = 0;

/* Virtual MDF Climate State (0x1ED): Default A/C ON (Bit 3=0), Mono/Sync Mode (Bit 4=0) */
static uint8_t s_mdf_1ed_state             = 0x00;
static bool    s_mdf_1ed_init              = false;

/* Feature enables (Cmd 0x71 and Cmd 0x72) telecoded in BSI */
static uint8_t s_feature_enable_1[2] = { 0x60, 0x12 };
static uint8_t s_feature_enable_2[8] = { 0x00, 0x01, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00 };

/* Convert Byte 2 lower nibble (B2[3:0]) Follow-Me-Home delay code to seconds:
 * 0x00 = 0s (OFF), 0x01 = 15s, 0x02 = 30s, 0x03 = 45s, 0x04 = 60s. */
static inline uint8_t delay_code_to_sec(uint8_t byte2) {
    switch (byte2 & 0x0FU) {
        case 0x01U: return 15;
        case 0x02U: return 30;
        case 0x03U: return 45;
        case 0x04U: return 60;
        default:    return 0;
    }
}

void psa_car_config_init(void) {
    s_cached_0x361_raw[0] = 0x01;
    s_cached_0x361_raw[1] = 0x01;
    s_cached_0x361_raw[2] = 0x91;
    s_cached_0x361_raw[3] = 0x40;
    s_cached_0x361_raw[4] = 0x30;
    s_cached_0x361_raw[5] = 0x10;
    s_cached_0x361_valid  = false;

    s_bsi_profile1_raw[0] = 0x01;
    s_bsi_profile1_raw[1] = 0x03;
    s_bsi_profile1_raw[2] = 0xB1;
    s_bsi_profile1_raw[3] = 0x40;
    s_bsi_profile1_raw[4] = 0x00;
    s_bsi_profile1_raw[5] = 0xD0;
    s_bsi_profile1_raw[6] = 0x00;
    s_bsi_profile1_raw[7] = 0x10;
    s_bsi_profile1_valid  = false;

    memcpy(s_desired_15b_raw, s_cold_boot_15b_raw, 8);
    s_downlink_pending_ticks = 0;

    s_last_mdf_seen_ms = 0;

    s_mdf_trip_page_mask        = PSA_MDF_TRIP_PAGE_IDLE;
    s_last_viewed_trip          = PSA_MDF_TRIP_PAGE_IDLE;
    s_mdf_trip_reset_mask       = 0x00;
    s_mdf_reset_ticks           = 0;
    s_mdf_trip_inactivity_ticks = 0;
    s_periodic_500ms_ticks      = 0;
    s_periodic_1000ms_ticks     = 0;
    s_mdf_3f6_counter           = 0;

    s_mdf_1ed_state             = 0x00;
    s_mdf_1ed_init              = false;

    s_feature_enable_1[0] = 0x60;
    s_feature_enable_1[1] = 0x12;

    memset(s_feature_enable_2, 0, sizeof(s_feature_enable_2));
    s_feature_enable_2[0] = 0x00;
    s_feature_enable_2[1] = 0x01;
    s_feature_enable_2[2] = 0x80;
}

void psa_clim_sync_1ed_from_1e3(const uint8_t *data, uint8_t dlc) {
    if (!data || dlc < 7) return;

    bool mdf_present = psa_car_config_is_mdf_present();
    if (!s_mdf_1ed_init || mdf_present) {
        bool ac_off      = (data[0] & 0x40U) != 0;
        bool dual_mode   = (data[0] & 0x01U) != 0;
        bool zones_match = (data[2] == data[3]) &&
                           ((data[4] & 0xF0U) == (data[5] & 0xF0U));
        /* On Virtual MDF boot, default to Mono/Sync when L/R temperatures and airflow
         * settings match instead of latching the Climate ECU's cold-boot Dual flag. */
        if (!mdf_present && zones_match) {
            dual_mode = false;
        }
        s_mdf_1ed_state = (uint8_t)((dual_mode ? 0x10U : 0x00U) | (ac_off ? 0x08U : 0x00U));
        s_mdf_1ed_init  = true;
    }
}

hal_status_t psa_clim_send_1ed(void) {
    can_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.id      = PSA_CAN_ID_MDF_CLIM_REQ_1ED; /* 0x1ED */
    frame.dlc     = 1;
    frame.data[0] = s_mdf_1ed_state;
    return hal_can_send(&frame);
}

uint8_t psa_clim_get_1ed_state(void) {
    return s_mdf_1ed_state;
}

void psa_car_config_notify_mdf_seen(void) {
    uint32_t now = hal_get_tick_ms();
    s_last_mdf_seen_ms = (now == UINT32_MAX) ? UINT32_MAX : (now + 1U);
}

bool psa_car_config_is_mdf_present(void) {
    if (s_last_mdf_seen_ms == 0U) return false;
    return (uint32_t)(hal_get_tick_ms() - (s_last_mdf_seen_ms - 1U)) < 3000U;
}

bool psa_car_config_is_cached_valid(void) {
    return s_bsi_profile1_valid || (s_downlink_pending_ticks > 0);
}

void psa_car_config_update_from_bsi(const uint8_t *data, uint8_t dlc) {
    if (!data || dlc < 8) return;
    /* Valid Profile 1 frame: B0[2]==0 (valid), B0[1:0]==1 (Profile 1) */
    if ((data[0] & 0x07U) != 0x01U) return;

    memcpy(s_bsi_profile1_raw, data, 8);
    s_bsi_profile1_valid = true;

    if (psa_car_config_is_mdf_present()) {
        /* Physical MDF has authority; clear any pending virtual MDF downlink */
        s_downlink_pending_ticks = 0;
        memcpy(s_desired_15b_raw, data, 8);
    } else if (s_downlink_pending_ticks > 0) {
        /* Check if BSI has acknowledged and committed the requested setting */
        if (memcmp(s_bsi_profile1_raw, s_desired_15b_raw, 8) == 0) {
            s_downlink_pending_ticks = 0; /* Latch confirmed by BSI */
        }
    } else {
        /* Idle tracking: keep desired 15B aligned with ground truth BSI */
        memcpy(s_desired_15b_raw, data, 8);
    }
}

void psa_decode_config_0x361(const uint8_t *data, uint8_t dlc) {
    if (!data || dlc < 6) return;

    memcpy(s_cached_0x361_raw, data, 6);
    s_cached_0x361_valid = true;

    /*
     * 0x361 is Menu Availability (Equipment Mask), NOT Current Settings (RT4 SW 8.31).
     * Byte 0: profile_number (bits 2..0), profile_change_inhibit / INHIB_CHGT_PROFIL (bit 3, 0x08;
     *         gates Driver Profile Switch & Factory Reset only — never individual setting toggles)
     * Byte 1: boot_permanent_lock (bit 0, 0x01)
     * Byte 2: auto_headlights (bit 0, 0x01), follow_me_home (bit 4, 0x10),
     *         auto_door_lock (bit 6, 0x40), selective_door_unlock (bit 7, 0x80)
     * Byte 3: rear_wiper_reverse (bit 5, 0x20), drl_present (bit 6, 0x40),
     *         directional_headlights (bit 7, 0x80)
     * Byte 4: ambiance_lighting (bit 2, 0x04), emf_present (bit 4, 0x10),
     *         aas_combined (bit 5, 0x20), aas_audible (bit 6, 0x40), aas_visual (bit 7, 0x80)
     * Byte 5: tpms_present (bits 6..4, 0x70)
     */

    /* Cmd 0x71: CentralStateEnable1 (2 bytes) */
    uint8_t feat1_b0 = 0x00U;
    if (data[4] & 0x04U) {
        feat1_b0 |= 0x80U; /* Ambiance / mood lighting menu supported (B4[2]) */
    }
    if (data[4] & 0xE0U) {
        feat1_b0 |= 0x20U; /* Parking Radar (AAS) toggle supported (B4[7:5]) */
    }
    if (data[3] & 0x40U) {
        feat1_b0 |= 0x04U; /* Daytime running lights (DRL) supported (B3[6]) */
    }
    if (data[2] & 0x10U) {
        feat1_b0 |= 0x03U; /* Follow-Me-Home delay supported (B2[4]) */
    }
    s_feature_enable_1[0] = feat1_b0;

    uint8_t feat1_b1 = 0x00U;
    if (data[3] & 0x20U) {
        feat1_b1 |= 0x80U; /* Rear Wiper in Reverse (B3[5]) */
    }
    if (data[2] & 0x40U) {
        feat1_b1 |= 0x20U; /* Auto Door Lock (B2[6]) */
    }
    if (data[2] & 0x80U) {
        feat1_b1 |= 0x08U; /* Selective Door Unlock (B2[7]) */
    }
    s_feature_enable_1[1] = feat1_b1;

    /* Cmd 0x72: CentralStateEnable2 (8 bytes) */
    memset(s_feature_enable_2, 0, sizeof(s_feature_enable_2));
    uint8_t feat2_b0 = 0x01U; /* Drive Mode Profile supported */
    if (data[1] & 0x01U) {
        feat2_b0 |= 0x80U; /* Boot Permanent Lock / hinge panel (B1[0]) */
    }
    if (data[3] & 0x80U) {
        feat2_b0 |= 0x40U; /* Directional / adaptive headlights (B3[7]) */
    }
    if (data[5] & 0x70U) {
        feat2_b0 |= 0x02U; /* TPMS calibration reset (B5[6:4]) */
    }
    s_feature_enable_2[0] = feat2_b0;
    s_feature_enable_2[1] = 0x04U; /* Cluster dimmer */
    if (data[2] & 0x01U) {
        s_feature_enable_2[3] = 0x10U; /* Auto Headlights (B2[0]) */
    }
    s_feature_enable_2[5] = 0x02U; /* Zone temp sync */
}

void psa_car_config_get_feature_enables(uint8_t feat1[2], uint8_t feat2[8]) {
    if (feat1) {
        memcpy(feat1, s_feature_enable_1, 2);
    }
    if (feat2) {
        memcpy(feat2, s_feature_enable_2, 8);
    }
}

void psa_decode_config_0x260(vehicle_config_t *cfg, const uint8_t *data, uint8_t dlc) {
    if (!cfg || !data || dlc < 8) return;

    /* Profile 1 valid: B0[2]==0 (valid), B0[1:0]==1 (Profile 1) */
    if ((data[0] & 0x07U) != 0x01U) {
        return;
    }

    cfg->active_profile_id      = 1;
    cfg->selective_boot_unlock  = (data[1] & 0x80U) != 0;
    cfg->motorized_tailgate     = (data[1] & 0x20U) != 0;
    cfg->auto_door_lock         = (data[1] & 0x10U) != 0;
    cfg->directional_headlights = (data[2] & 0x80U) != 0;
    cfg->follow_me_home         = (data[2] & 0x20U) != 0;
    cfg->follow_me_home_sec     = cfg->follow_me_home ? delay_code_to_sec(data[2]) : 0;
    cfg->auto_lighting_enabled  = (data[2] & 0x10U) != 0;
    cfg->ambient_lighting_level = (data[3] & 0x80U) ? 1U : 0U;
    cfg->drl_enabled            = (data[3] & 0x40U) != 0;
    cfg->parking_radar_enabled  = (data[5] & 0xC0U) != 0;
    cfg->rear_wiper_reverse     = (data[5] & 0x10U) != 0;
}

hal_status_t psa_car_config_apply_downlink(uint8_t cmd_id, uint8_t setting_id, uint8_t val) {
    /* Physical MDF coexistence guard: never inject virtual MDF frames if physical EMF is on bus */
    if (psa_car_config_is_mdf_present()) {
        return HAL_STATUS_ERROR;
    }

    can_frame_t frame;
    memset(&frame, 0, sizeof(frame));

    if (cmd_id == 0x7B) {
        frame.id  = PSA_CAN_ID_BSI_PERSO_REQ_15B; /* 0x15B */
        frame.dlc = 8;
        memcpy(frame.data, (s_downlink_pending_ticks > 0) ? s_desired_15b_raw : (s_bsi_profile1_valid ? s_bsi_profile1_raw : s_desired_15b_raw), 8);
        frame.data[0] = 0x01; /* Profile 1, Bit 2 cleared = pending configuration write request */

        switch (setting_id) {
            case 0x01: /* Rear Wiper in Reverse (B5[4]) */
                if (val) frame.data[5] |= 0x10U;
                else     frame.data[5] &= (uint8_t)~0x10U;
                break;
            case 0x04: /* Selective Door Unlocking (B1[7]) */
                if (val) frame.data[1] |= 0x80U;
                else     frame.data[1] &= (uint8_t)~0x80U;
                break;
            case 0x05: /* Daytime Running Lights (B3[6]) */
                if (val) frame.data[3] |= 0x40U;
                else     frame.data[3] &= (uint8_t)~0x40U;
                break;
            case 0x06: /* Follow-Me-Home Headlamp Delay (B2[5] + B2[3:0]) */
                frame.data[2] &= (uint8_t)~0x2FU; /* Clear bit 5 (enable) and bits 3..0 (duration) */
                if (val == 1) {
                    frame.data[2] |= 0x21U; /* 15s */
                } else if (val == 2) {
                    frame.data[2] |= 0x22U; /* 30s */
                } else if (val == 3) {
                    frame.data[2] |= 0x24U; /* 60s */
                }
                /* val == 0 -> 0x00 (OFF: bit 5 and bits 3..0 cleared) */
                break;
            case 0x0A: /* Ambiance / Mood Lighting (B3[7], 1-bit toggle; never touch B2[3:0]) */
                if (val != 0) frame.data[3] |= 0x80U;
                else          frame.data[3] &= (uint8_t)~0x80U;
                break;
            case 0x0B: /* Parking Radar (AAS) Master Toggle (Visual B5[7] + Audible B5[6]) */
                if (val) frame.data[5] |= 0xC0U;
                else     frame.data[5] &= (uint8_t)~0xC0U;
                break;
            case 0x0C: /* Auto Door Lock while Driving (B1[4]) */
                if (val) frame.data[1] |= 0x10U;
                else     frame.data[1] &= (uint8_t)~0x10U;
                break;
            case 0x26: /* Adaptive / Directional Headlights (B2[7]) */
                if (val) frame.data[2] |= 0x80U;
                else     frame.data[2] &= (uint8_t)~0x80U;
                break;
            default:
                return HAL_STATUS_ERROR;
        }

        /* Update local demand buffer, start pending timeout, and inject to BSI */
        memcpy(s_desired_15b_raw, frame.data, 8);
        s_downlink_pending_ticks = PSA_DOWNLINK_PENDING_TICKS;
        return hal_can_send(&frame);
    }
    else if (cmd_id == 0x7D) {
        if (setting_id == 0x01) { /* Boot Permanent Locking (B1[5]) */
            frame.id  = PSA_CAN_ID_BSI_PERSO_REQ_15B;
            frame.dlc = 8;
            memcpy(frame.data, (s_downlink_pending_ticks > 0) ? s_desired_15b_raw : (s_bsi_profile1_valid ? s_bsi_profile1_raw : s_desired_15b_raw), 8);
            frame.data[0] = 0x01;
            if (val) frame.data[1] |= 0x20U;
            else     frame.data[1] &= (uint8_t)~0x20U;
            memcpy(s_desired_15b_raw, frame.data, 8);
            s_downlink_pending_ticks = PSA_DOWNLINK_PENDING_TICKS;
            return hal_can_send(&frame);
        }
        else if (setting_id == 0x02) { /* Directional Headlights (B2[7]) */
            frame.id  = PSA_CAN_ID_BSI_PERSO_REQ_15B;
            frame.dlc = 8;
            memcpy(frame.data, (s_downlink_pending_ticks > 0) ? s_desired_15b_raw : (s_bsi_profile1_valid ? s_bsi_profile1_raw : s_desired_15b_raw), 8);
            frame.data[0] = 0x01;
            if (val) frame.data[2] |= 0x80U;
            else     frame.data[2] &= (uint8_t)~0x80U;
            memcpy(s_desired_15b_raw, frame.data, 8);
            s_downlink_pending_ticks = PSA_DOWNLINK_PENDING_TICKS;
            return hal_can_send(&frame);
        }
        else if (setting_id == 0x03) { /* TPMS Calibration (no-op on 407 direct TPMS; never inject BSI-owned 0x221) */
            (void)val;
            return HAL_STATUS_OK;
        }
        else if (setting_id == 0x0B) { /* Driver Profile Select */
            /* RT4 SW 8.31 (C-018): 0x361 B0[3] (INHIB_CHGT_PROFIL) gates profile switch & factory reset only */
            if (s_cached_0x361_valid && (s_cached_0x361_raw[0] & 0x08U) != 0) {
                return HAL_STATUS_ERROR;
            }
            frame.id  = PSA_CAN_ID_BSI_PERSO_REQ_15B;
            frame.dlc = 8;
            /* RT4 set_current_profile: B0[2]=1 (B1..B7 invalid / profile-switch only), B1..B7 zeroed */
            memset(frame.data, 0, 8);
            frame.data[0] = (uint8_t)(0x04U | ((val & 0x01U) + 1U)); /* 0x05 = Profile 1, 0x06 = Profile 2 */
            memcpy(s_desired_15b_raw, frame.data, 8);
            s_downlink_pending_ticks = PSA_DOWNLINK_PENDING_TICKS;
            return hal_can_send(&frame);
        }
        else if (setting_id == 0x17) { /* Automatic Headlights / Auto Light (B2[4]) */
            frame.id  = PSA_CAN_ID_BSI_PERSO_REQ_15B;
            frame.dlc = 8;
            memcpy(frame.data, (s_downlink_pending_ticks > 0) ? s_desired_15b_raw : (s_bsi_profile1_valid ? s_bsi_profile1_raw : s_desired_15b_raw), 8);
            frame.data[0] = 0x01;
            if (val) frame.data[2] |= 0x10U;
            else     frame.data[2] &= (uint8_t)~0x10U;
            memcpy(s_desired_15b_raw, frame.data, 8);
            s_downlink_pending_ticks = PSA_DOWNLINK_PENDING_TICKS;
            return hal_can_send(&frame);
        }
        else if (setting_id == 0x24) { /* Zone Temp Sync (Mono/Dual) */
            /* val == 1 -> Mono (clear Bit 4), val == 0 -> Dual (set Bit 4) */
            if (val) {
                s_mdf_1ed_state &= (uint8_t)~0x10U;
            } else {
                s_mdf_1ed_state |= 0x10U;
            }
            s_mdf_1ed_init = true;
            return psa_clim_send_1ed();
        }
    }
    else if (cmd_id == 0x3B) {
        if (setting_id == 0x02) { /* A/C Switch: val=1 -> A/C ON (clear Bit 3), val=0 -> A/C OFF (set Bit 3) */
            if (val) {
                s_mdf_1ed_state &= (uint8_t)~0x08U;
            } else {
                s_mdf_1ed_state |= 0x08U;
            }
            s_mdf_1ed_init = true;
            return psa_clim_send_1ed();
        }
        else if (setting_id == 0x0F) { /* Climate Dual/Mono Sync: val=1 -> Mono (clear Bit 4), val=0 -> Dual (set Bit 4) */
            if (val) {
                s_mdf_1ed_state &= (uint8_t)~0x10U;
            } else {
                s_mdf_1ed_state |= 0x10U;
            }
            s_mdf_1ed_init = true;
            return psa_clim_send_1ed();
        }
    }
    else if (cmd_id == 0x8A) { /* Raise / RZC HVAC Downlink */
        if (setting_id == 0x02) { /* A/C Toggle or Set */
            if (val == 0xFF || val == 0x02) {
                s_mdf_1ed_state ^= 0x08U;
            } else if (val == 1) {
                s_mdf_1ed_state &= (uint8_t)~0x08U; /* A/C ON */
            } else {
                s_mdf_1ed_state |= 0x08U;          /* A/C OFF */
            }
            s_mdf_1ed_init = true;
            return psa_clim_send_1ed();
        }
        else if (setting_id == 0x0B) { /* Dual Toggle or Set */
            if (val == 0xFF || val == 0x02) {
                s_mdf_1ed_state ^= 0x10U;
            } else if (val == 1) {
                s_mdf_1ed_state &= (uint8_t)~0x10U; /* Mono */
            } else {
                s_mdf_1ed_state |= 0x10U;          /* Dual */
            }
            s_mdf_1ed_init = true;
            return psa_clim_send_1ed();
        }
    }

    return HAL_STATUS_ERROR;
}

void psa_car_config_get_cached(vehicle_config_t *cfg) {
    if (!cfg) return;
    if (s_downlink_pending_ticks > 0) {
        psa_decode_config_0x260(cfg, s_desired_15b_raw, 8);
    } else if (s_bsi_profile1_valid) {
        psa_decode_config_0x260(cfg, s_bsi_profile1_raw, 8);
    } else {
        psa_decode_config_0x260(cfg, s_desired_15b_raw, 8);
    }
}

static hal_status_t psa_car_config_send_0x0df(bool audio_menu_active) {
    /* 0x0DF (DLC 3): 10 00 50 idle, 10 00 70 (B2 Bit 5 = 0x20) while RD4 0x1E5 DSP menu is active.
     * Physical EMF-C sets Bit 5 to acknowledge the audio popup; without it, RD4 aborts 0x1E5 after ~1.6-2.1s
     * instead of holding the full ~7.2s idle timeout. */
    can_frame_t frame_0df;
    memset(&frame_0df, 0, sizeof(frame_0df));
    frame_0df.id      = PSA_CAN_ID_MDF_STATUS_0DF;
    frame_0df.dlc     = 3;
    frame_0df.data[0] = 0x10;
    frame_0df.data[1] = 0x00;
    frame_0df.data[2] = audio_menu_active ? 0x70 : 0x50;
    return hal_can_send(&frame_0df);
}

void psa_car_config_notify_audio_menu(bool active) {
    if (psa_car_config_is_mdf_present()) {
        return;
    }

    const vehicle_state_t *st = can_router_get_state();
    if (st == NULL || (st->ignition_state != VEHICLE_IGNITION_ON &&
                       st->ignition_state != VEHICLE_IGNITION_ACC)) {
        return;
    }

    psa_car_config_send_0x0df(active);
}

static hal_status_t psa_car_config_send_0x167(void) {
    can_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.id      = PSA_CAN_ID_MDF_TRIP_CMD_167;
    frame.dlc     = 8;
    frame.data[0] = (uint8_t)(s_mdf_trip_page_mask | s_mdf_trip_reset_mask);
    frame.data[1] = 0x06;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0x7F; /* RT4 8.31 MSG_Emission_Default_Values_Tab[8] static unavailable sentinel */
    frame.data[5] = 0xFF;
    return hal_can_send(&frame);
}

uint8_t psa_car_config_get_trip_page_mask(void) {
    return s_mdf_trip_page_mask;
}

void psa_car_config_set_trip_reset(uint8_t trip_index) {
    if (trip_index == 1) {
        s_mdf_trip_page_mask        = PSA_MDF_TRIP_PAGE_TRIP1;
        s_last_viewed_trip          = PSA_MDF_TRIP_PAGE_TRIP1;
        s_mdf_trip_reset_mask       = 0x80;
        s_mdf_reset_ticks           = 20; /* 20 frames @ 100ms = 2000 ms burst duration */
        s_mdf_trip_inactivity_ticks = 70; /* Keep on screen for 7s before reverting to idle 0x08 */
    } else if (trip_index == 2) {
        s_mdf_trip_page_mask        = PSA_MDF_TRIP_PAGE_TRIP2;
        s_last_viewed_trip          = PSA_MDF_TRIP_PAGE_TRIP2;
        s_mdf_trip_reset_mask       = 0x40;
        s_mdf_reset_ticks           = 20; /* 20 frames @ 100ms = 2000 ms burst duration */
        s_mdf_trip_inactivity_ticks = 70; /* Keep on screen for 7s before reverting to idle 0x08 */
    }
}

void psa_car_config_cycle_trip_page(void) {
    if (psa_car_config_is_mdf_present()) return;
    if (s_last_viewed_trip == PSA_MDF_TRIP_PAGE_IDLE) {
        /* Cold boot / first press: show Instantaneous */
        s_mdf_trip_page_mask = PSA_MDF_TRIP_PAGE_INSTANT;
    } else if (s_last_viewed_trip == PSA_MDF_TRIP_PAGE_INSTANT) {
        /* Advance to Trip 1 */
        s_mdf_trip_page_mask = PSA_MDF_TRIP_PAGE_TRIP1;
    } else if (s_last_viewed_trip == PSA_MDF_TRIP_PAGE_TRIP1) {
        /* Advance to Trip 2 */
        s_mdf_trip_page_mask = PSA_MDF_TRIP_PAGE_TRIP2;
    } else {
        /* Advance to Instantaneous */
        s_mdf_trip_page_mask = PSA_MDF_TRIP_PAGE_INSTANT;
    }
    s_last_viewed_trip          = s_mdf_trip_page_mask;
    s_mdf_trip_inactivity_ticks = 70; /* 7-second timeout for ALL trip pages (matches RT4 DisplayScreenZ3) */
    psa_car_config_send_0x167();
}

void psa_car_config_periodic_100ms(void) {
    if (psa_car_config_is_mdf_present()) {
        return;
    }

    const vehicle_state_t *st = can_router_get_state();
    if (st == NULL || (st->ignition_state != VEHICLE_IGNITION_ON &&
                       st->ignition_state != VEHICLE_IGNITION_ACC)) {
        s_periodic_500ms_ticks  = 0;
        s_periodic_1000ms_ticks = 0;
        return;
    }

    if (s_mdf_reset_ticks > 0) {
        s_mdf_reset_ticks--;
        if (s_mdf_reset_ticks == 0) {
            s_mdf_trip_reset_mask = 0x00;
        }
    }

    if (s_downlink_pending_ticks > 0) {
        s_downlink_pending_ticks--;
        if (s_downlink_pending_ticks == 0) {
            /* Timeout: BSI rejected requested setting or write failed.
             * Revert desired 15B back to confirmed BSI state (or cold-boot sentinel). */
            if (s_bsi_profile1_valid) {
                memcpy(s_desired_15b_raw, s_bsi_profile1_raw, 8);

                vehicle_state_t *st_rw = (vehicle_state_t *)can_router_get_state();
                if (st_rw) {
                    psa_decode_config_0x260(&st_rw->config, s_bsi_profile1_raw, 8);
                    st_rw->dirty.config = true;
                }
            } else {
                memcpy(s_desired_15b_raw, s_cold_boot_15b_raw, 8);
            }
        }
    }

    if (s_mdf_trip_inactivity_ticks > 0) {
        s_mdf_trip_inactivity_ticks--;
        if (s_mdf_trip_inactivity_ticks == 0) {
            s_mdf_trip_page_mask = PSA_MDF_TRIP_PAGE_IDLE; /* Revert to 0x08 (Zone 3 closed / Audio screen) */
        }
    }

    /* 500 ms periodic cadence: 0x0DF (display heartbeat), 0x1ED (climate demand), 0x15B (BSI config) */
    if (++s_periodic_500ms_ticks >= 5) {
        s_periodic_500ms_ticks = 0;

        /* 0x0DF (DLC 3): 10 00 50 idle, 10 00 70 while RD4 DSP menu (0x1E5 active_mode >= 2) is open */
        psa_car_config_send_0x0df(st->audio.valid && st->audio.active_mode >= 2);

        /* 0x1ED (DLC 1): [s_mdf_1ed_state] */
        psa_clim_send_1ed();

        /* 0x15B (DLC 8): Virtual MDF Profile 1 personalization demand / keep-alive */
        can_frame_t frame_15b;
        memset(&frame_15b, 0, sizeof(frame_15b));
        frame_15b.id  = PSA_CAN_ID_BSI_PERSO_REQ_15B;
        frame_15b.dlc = 8;
        memcpy(frame_15b.data, s_desired_15b_raw, 8);
        hal_can_send(&frame_15b);
    }

    /* 1000 ms periodic cadence: 0x525 (diag), 0x3F6 (clock/trip) */
    if (++s_periodic_1000ms_ticks >= 10) {
        s_periodic_1000ms_ticks = 0;

        /* 0x525 (DLC 8): 05 00 01 00 00 00 00 00 */
        can_frame_t frame_525;
        memset(&frame_525, 0, sizeof(frame_525));
        frame_525.id = PSA_CAN_ID_MDF_DIAG_525;
        frame_525.dlc = 8;
        frame_525.data[0] = 0x05;
        frame_525.data[1] = 0x00;
        frame_525.data[2] = 0x01;
        hal_can_send(&frame_525);

        /* 0x3F6 (DLC 7): 00 00 <counter> 00 00 C0 01 */
        can_frame_t frame_3f6;
        memset(&frame_3f6, 0, sizeof(frame_3f6));
        frame_3f6.id = PSA_CAN_ID_MDF_TRIP_3F6;
        frame_3f6.dlc = 7;
        frame_3f6.data[2] = s_mdf_3f6_counter++;
        frame_3f6.data[5] = 0xC0;
        frame_3f6.data[6] = 0x01;
        hal_can_send(&frame_3f6);
    }

    /* 100 ms periodic cadence: 0x167 (DLC 8) Virtual MDF supervisory & trip page frame.
     * Required by the BSI at 10 Hz (100 ms) to keep the MFD presence watchdog alive
     * and accept 0x15B EEPROM personalization writes. */
    psa_car_config_send_0x167();
}

#endif /* CANBOX_HAS_PROFILE_PSA */
