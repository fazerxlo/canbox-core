#include "core/canbox_config.h"
typedef int canbox_unused_tu_t;

#if CANBOX_HAS_PROFILE_PSA

#include "profiles/peugeot_407.h"
#include "profiles/psa_source_arbiter.h"
#include "core/can_router.h"
#include "hal/hal_can.h"
#include "hal/hal_system.h"
#include <string.h>

static void psa_rd4_send_isotp_fc(const vehicle_radio_t *radio, uint32_t fc_can_id) {
    if (!radio || !radio->present || can_router_is_bus_sleeping() || psa_car_config_is_mdf_present()) {
        return;
    }

    can_frame_t fc = {0};
    fc.id      = fc_can_id;
    fc.dlc     = 3;
    fc.data[0] = 0x30; /* Flow Control: Clear To Send (CTS) */
    fc.data[1] = 0x00; /* Block Size: 0 (send all remaining CFs without waiting) */
    fc.data[2] = 0x0A; /* STmin: 10 ms separation time (matches OEM 407 EMF display) */
    hal_can_send(&fc);
}

/* --------------------------------------------------------------------------
 * 1.7 RD4 Radio Volume & Audio Settings (DSP)
 * Note: CAN 0x1A0 is Blaupunkt 7-ID CDC mode status (DLC 2, e.g. 92 00),
 * not a JBL amplifier frame (C-011). Audio/DSP uses 0x1A5 (1B) and 0x1E5 (7B).
 * -------------------------------------------------------------------------- */
static inline uint8_t rd4_clamp18(int val) {
    if (val < 0) return 0;
    if (val > 18) return 18;
    return (uint8_t)val;
}

bool psa_decode_rd4_volume_0x1a5(const uint8_t *data, uint8_t dlc, vehicle_audio_settings_t *audio) {
    if (!data || !audio || dlc < 1) {
        return false;
    }

    if (data[0] == 0x00 && audio->valid && audio->master_volume > 2) {
        /* Reject uninitialized 0x00 reset transient frame when volume was > 2 */
        return false;
    }

    uint8_t new_vol = data[0] & 0x1F;
    if (new_vol > 30) {
        new_vol = 30;
    }

    /* Bits [7:5]:
     * 0x00 (0b000) -> Volume knob is actively rotating / changing
     * 0xE0 (0b111) -> Volume knob is idle / stationary
     * 0x80 (0b100) -> Mute active (isolated bit 7)
     */
    uint8_t status_flags = data[0] & 0xE0;
    bool is_turning = (status_flags == 0x00);
    bool is_muted   = (status_flags == 0x80);

    /* data[0] == 0x00 is stationary/idle when volume is already 0 or at cold boot */
    if (data[0] == 0x00 && (!audio->valid || audio->master_volume == 0)) {
        is_turning = false;
    }

    uint8_t prev_mode = audio->active_mode;
    uint8_t new_mode;
    if (is_turning || is_muted) {
        new_mode = 1; /* Master volume active */
    } else if (prev_mode == 1) {
        new_mode = 0; /* Stopped rotating -> dismiss volume OSD */
    } else {
        new_mode = prev_mode; /* Retain active DSP mode if user was in DSP menu */
    }

    bool changed = (!audio->valid) ||
                   (new_vol != audio->master_volume) ||
                   (is_muted != audio->is_muted) ||
                   (new_mode != prev_mode);

    audio->master_volume = new_vol;
    audio->is_muted      = is_muted;
    audio->active_mode   = new_mode;
    audio->valid         = true;

    return changed;
}

bool psa_decode_rd4_audio_settings_0x1e5(const uint8_t *data, uint8_t dlc, vehicle_audio_settings_t *audio) {
    if (!data || !audio || dlc < 7) {
        return false;
    }

    uint8_t new_bal   = rd4_clamp18(((int)(data[0] & 0x7F) - 63) + 9);
    uint8_t new_fad   = rd4_clamp18(((int)(data[1] & 0x7F) - 63) + 9);
    uint8_t new_bass  = rd4_clamp18(((int)(data[2] & 0x7F) - 63) + 9);
    uint8_t new_treb  = rd4_clamp18(((int)(data[4] & 0x7F) - 63) + 9);
    bool    new_loud  = (data[5] & 0x40) != 0;
    bool    new_spd   = ((data[5] & 0x07) == 0x07);

    uint8_t new_eq;
    switch (data[6] & 0xBF) {
        case 0x07: new_eq = 1; break; /* Classical */
        case 0x0B: new_eq = 2; break; /* Jazz-Blues */
        case 0x0F: new_eq = 3; break; /* Pop-Rock */
        case 0x13: new_eq = 4; break; /* Vocals */
        case 0x17: new_eq = 5; break; /* Techno */
        default:   new_eq = 0; break; /* None */
    }

    uint8_t dsp_mode = 0;
    if (data[2] & 0x80)      dsp_mode = 2; /* Bass */
    else if (data[4] & 0x80) dsp_mode = 3; /* Treble */
    else if (data[0] & 0x80) dsp_mode = 4; /* Balance */
    else if (data[1] & 0x80) dsp_mode = 5; /* Fader */
    else if (data[5] & 0x80) dsp_mode = 6; /* Loudness */
    else if (data[5] & 0x10) dsp_mode = 7; /* Speed Volume */
    else if (data[6] & 0x40) dsp_mode = 8; /* Equalizer */
    else                     dsp_mode = 0; /* None / Closed */

    uint8_t prev_mode = audio->active_mode;
    uint8_t new_mode;
    if (dsp_mode >= 2) {
        new_mode = dsp_mode;
    } else if (prev_mode >= 2) {
        new_mode = 0; /* DSP menu dismissed / closed */
    } else {
        new_mode = prev_mode; /* Retain volume active mode (1) or idle (0) */
    }

    bool values_changed = (!audio->valid) ||
                          (audio->balance != new_bal) ||
                          (audio->fader != new_fad) ||
                          (audio->bass != new_bass) ||
                          (audio->treble != new_treb) ||
                          (audio->loudness != new_loud) ||
                          (audio->speed_volume != new_spd) ||
                          (audio->eq_preset != new_eq);

    bool mode_changed = (new_mode != prev_mode);

    audio->balance      = new_bal;
    audio->fader        = new_fad;
    audio->bass         = new_bass;
    audio->treble       = new_treb;
    audio->loudness     = new_loud;
    audio->speed_volume = new_spd;
    audio->eq_preset    = new_eq;
    audio->active_mode  = new_mode;
    audio->valid        = true;

    return (mode_changed || values_changed);
}

/* --------------------------------------------------------------------------
 * 1.8 RD4 Radio & CD Changer Media Data
 * -------------------------------------------------------------------------- */
void psa_decode_cd_changer_0x3a6(const uint8_t *data, uint8_t dlc, cd_changer_state_t *cdc) {
    if (!data || !cdc || dlc < 7) return;
    memset(cdc, 0, sizeof(*cdc));

    cdc->disc_slot    = data[1];
    cdc->track_num    = data[2];
    cdc->total_tracks = data[3];
    cdc->elapsed_min  = data[4];
    cdc->elapsed_sec  = data[5];
    cdc->play_flags   = data[6];
}

void psa_decode_rds_name_0x396(const uint8_t *data, uint8_t dlc, char out_name[9]) {
    if (!data || !out_name) return;
    size_t len = (dlc > 8) ? 8 : (size_t)dlc;
    memcpy(out_name, data, len);
    out_name[len] = '\0';
}

typedef struct {
    uint8_t  buffer[72]; /* max 0x0A4 payload is 68 bytes */
    uint16_t total_length;
    uint16_t received_length;
    uint8_t  next_sn;
    bool     active;
} psa_isotp_0a4_ctx_t;

static psa_isotp_0a4_ctx_t s_rd4_0a4_isotp;
static psa_isotp_rx_ctx_t  s_rd4_list_isotp_ctx;
static bool s_have_0x265 = false;
static bool s_cd_disc_present = true;
static uint8_t s_transition_mute_counter = 0;

void psa_rd4_media_init(vehicle_media_t *media, psa_isotp_rx_ctx_t *isotp) {
    s_have_0x265 = false;
    s_cd_disc_present = true;
    s_transition_mute_counter = 0;
    if (media) {
        memset(media, 0, sizeof(*media));
        media->radio.source_mode = 0xFF; /* Standby / Off */
        memset(media->radio.station_name, ' ', 8);
        media->radio.station_name[8] = '\0';
    }
    if (isotp) {
        memset(isotp, 0, sizeof(*isotp));
    }
    memset(&s_rd4_0a4_isotp, 0, sizeof(s_rd4_0a4_isotp));
    memset(&s_rd4_list_isotp_ctx, 0, sizeof(s_rd4_list_isotp_ctx));
}

void psa_rd4_reset_isotp(void) {
    s_transition_mute_counter = 0;
    memset(&s_rd4_0a4_isotp, 0, sizeof(s_rd4_0a4_isotp));
    memset(&s_rd4_list_isotp_ctx, 0, sizeof(s_rd4_list_isotp_ctx));
}

void psa_rd4_process_can_0x165(vehicle_radio_t *radio, const uint8_t *data, uint8_t dlc) {
    if (!radio || !data || dlc < 1) return;

    /* A completely zeroed frame (0x00 00 00 00) occurs during a transient warm reset of RD4
     * MCU and must be ignored while radio is initializing, while clearing arbiter source. */
    if (data[0] == 0x00) {
        psa_source_arbiter_process_can_0x165(0xFF, 0);
        return;
    }

    radio->present = true;
    /* Bits [7:6] == 0 with non-zero status (e.g. 0x08 standby bit) indicates radio is in deep sleep / standby. */
    radio->sleep = ((data[0] & 0xC0) == 0);

    /* Check for source transition mute:
     * When RD4 is switching sources (e.g. Tuner -> CD -> AUX), it temporarily mutes audio
     * by clearing bit 7 (data[0] == 0x48) while byte 1 indicates transition status (0xC0 or 0xD0).
     * During this transient mute, RD4 is NOT turned off.
     * Note: A source transition can only occur if the radio was already powered and active.
     * If the radio is off (power_status == 0 or source_mode == 0xFF), 0x48 indicates radio is off/standby. */
    bool is_source_transition_mute = (radio->power_status != 0 && radio->source_mode < 0xFF) &&
                                     ((data[0] & 0xC0) == 0x40) && (dlc >= 2) &&
                                     (data[1] == 0xC0 || data[1] == 0xD0);

    /* Bit 7 of byte 0: radio audio power on/off (or source transition mute) */
    bool radio_powered = ((data[0] & 0x80) != 0) || is_source_transition_mute;
    if (!radio_powered) {
        radio->source_mode = 0xFF;
        radio->power_status = 0x00;
        s_transition_mute_counter = 0;
        psa_source_arbiter_process_can_0x165(radio->source_mode, radio->power_status);
        return;
    }

    if (dlc < 3) {
        if (radio->power_status == 0) {
            radio->power_status = is_source_transition_mute ? 3 : 1;
        }
        return;
    }

    uint8_t power = is_source_transition_mute ? 3 : 1;
    uint8_t rd4_src_nibble = (data[2] >> 4) & 0x0F;
    switch (rd4_src_nibble) {
        case 0x1: /* Tuner */
            s_transition_mute_counter = 0;
            radio->source_mode = radio->band;
            if (power != 3 && radio->power_status == 0x02) {
                /* Preserve seeking status */
            } else {
                radio->power_status = power;
            }
            break;
        case 0x2: /* Internal CD */
            s_transition_mute_counter = 0;
            radio->source_mode = 0x20;
            radio->power_status = power;
            break;
        case 0x3: /* CDC */
            s_transition_mute_counter = 0;
            radio->source_mode = 0x31;
            radio->power_status = power;
            break;
        case 0x4: /* AUX 1 (Input 1) */
            s_transition_mute_counter = 0;
            radio->source_mode = 0x40;
            radio->power_status = power;
            break;
        case 0x5: /* AUX 2 (Input 2) */
            s_transition_mute_counter = 0;
            radio->source_mode = 0x41;
            radio->power_status = power;
            break;
        case 0x0: /* Transitioning / Unassigned */
            if (is_source_transition_mute) {
                if (++s_transition_mute_counter >= 10) {
                    /* Source transition timed out (>1000ms): radio was turned off */
                    radio->source_mode = 0xFF;
                    radio->power_status = 0x00;
                    s_transition_mute_counter = 0;
                } else {
                    /* Retain current source_mode during source transition mute */
                    radio->power_status = 3;
                }
            } else {
                if (radio->source_mode < 0x20) {
                    radio->source_mode = 0xFF;
                }
                radio->power_status = power;
                s_transition_mute_counter = 0;
            }
            break;
        default:
            s_transition_mute_counter = 0;
            radio->source_mode = 0xFF;
            radio->power_status = power;
            break;
    }

    psa_source_arbiter_process_can_0x165(radio->source_mode, radio->power_status);
}

void psa_rd4_process_can_0x225(vehicle_radio_t *radio, const uint8_t *data, uint8_t dlc) {
    if (!radio || !data || dlc < 5) return;

    /* Indicator flags: if 0x265 (INFO_TUNER / ETAT_RDS) is present on the bus, 0x265 is
     * authoritative for TA (bit 7, 0x80) and Stereo ST (bit 6, 0x40). Otherwise fallback to 0x225 bit 2 (0x04) for TA. */
    uint8_t flags = (radio->indicators & 0x40); /* preserve Stereo */
    if (s_have_0x265) {
        flags |= (radio->indicators & 0x80);
    } else {
        if (data[0] & 0x04) flags |= 0x80;
    }

    radio->indicators = flags;
    if (data[0] & 0x20) radio->indicators |= 0x20; /* RDS */
    if (data[0] & 0x40) radio->indicators |= 0x10; /* SCAN */
    if (radio->radio_text_len > 0) radio->indicators |= 0x04; /* RDTEXT */

    /* Seeking / Tuning status (only when radio is in normal playing/seeking state, never overwrite transition mute 3) */
    if (radio->power_status == 0x01 || radio->power_status == 0x02) {
        if (data[0] & 0x08) {
            radio->power_status = 0x02; /* Seeking */
        } else if (radio->power_status == 0x02) {
            radio->power_status = 0x01; /* Restored to playing */
        }
    }

    /* Preset memory: 0=manual, 1..6 */
    radio->preset_slot = (data[1] >= 0x10) ? ((data[1] >> 4) & 0x0F) : (data[1] & 0x0F);

    /* Band conversion:
     * Hiworld Peugeot OriginalTuner maps:
     *   0x00 -> "FM", 0x01 -> "FM1", 0x02 -> "FM2", 0x03 -> "FM3", 0x04 -> "FM-AST"
     *   0x10 -> "AM", 0x11 -> "AM1", 0x12 -> "AM2", 0x13 -> "AM-AST"
     * PSA CAN 0x225 data[2]:
     *   0x10 / 0x90: FM1
     *   0x20 / 0xA0: FM2
     *   0x40 / 0xC0: FM-AST
     *   0x50 / 0xD0: AM
     */
    uint8_t raw_band = data[2];
    if (raw_band == 0x10 || raw_band == 0x90)      radio->band = 0x01; /* FM1 */
    else if (raw_band == 0x20 || raw_band == 0xA0) radio->band = 0x02; /* FM2 */
    else if (raw_band == 0x40 || raw_band == 0xC0) radio->band = 0x04; /* FM-AST */
    else if (raw_band == 0x50 || raw_band == 0xD0) radio->band = 0x10; /* AM */

    /* Frequency conversion: Raw to 0.1 MHz */
    uint16_t raw_freq = ((uint16_t)data[3] << 8) | data[4];
    uint16_t new_freq_0_1mhz;
    if (radio->band < 0x10) {
        /* FM: Freq * 10 = (raw / 2) + 500 */
        new_freq_0_1mhz = (raw_freq / 2) + 500;
    } else {
        /* AM: kHz direct */
        new_freq_0_1mhz = raw_freq;
    }

    /* Only clear station name and radio text when frequency changes; on the same frequency,
     * 0x2A5 (NOM_STATION) and 0x0A4 (TEXTE_RADIO) are authoritative. */
    if (radio->freq_0_1mhz != new_freq_0_1mhz) {
        radio->freq_0_1mhz = new_freq_0_1mhz;
        memset(radio->station_name, ' ', 8);
        radio->station_name[8] = '\0';
        radio->radio_text[0] = '\0';
        radio->radio_text_len = 0;
    }

    /* Cache frequency into preset slot (1..6) if valid preset active */
    if (radio->preset_slot >= 1 && radio->preset_slot <= 6) {
        uint8_t slot_idx = radio->preset_slot - 1;
        if (radio->preset_freqs[slot_idx] != radio->freq_0_1mhz) {
            radio->preset_freqs[slot_idx] = radio->freq_0_1mhz;
        }
    }

    /* Only update active source_mode if currently in Tuner mode (< 0x20).
     * Never overwrite OFF (0xFF) or external sources (AUX/CD/CDC >= 0x20). */
    if (radio->source_mode < 0x20) {
        radio->source_mode = radio->band;
    }

    psa_source_arbiter_process_can_0x225(radio->preset_slot, radio->freq_0_1mhz);
}

void psa_rd4_process_can_0x265(vehicle_radio_t *radio, const uint8_t *data, uint8_t dlc) {
    if (!radio || !data || dlc < 1) return;
    s_have_0x265 = true;

    /* Bit 4 (0x10): TA (Traffic Announcement) -> Hiworld bit 7 (0x80) */
    if (data[0] & 0x10) {
        radio->indicators |= 0x80;
    } else {
        radio->indicators &= ~0x80;
    }

    /* Bit 5 (0x20): Stereo Reception (ST) -> Hiworld bit 6 (0x40) */
    if (data[0] & 0x20) {
        radio->indicators |= 0x40;
    } else {
        radio->indicators &= ~0x40;
    }
}

void psa_rd4_process_can_0x2a5(vehicle_radio_t *radio, const uint8_t *data, uint8_t dlc) {
    if (!radio || !data || dlc < 8) return;

    /* Check if frame is all 0x00 or all spaces (no RDS signal) */
    bool all_empty = true;
    for (size_t i = 0; i < 8; i++) {
        if (data[i] != 0x00 && data[i] != ' ') {
            all_empty = false;
            break;
        }
    }

    if (all_empty) {
        memset(radio->station_name, ' ', 8);
        radio->station_name[8] = '\0';
    } else {
        memcpy(radio->station_name, data, 8);
        radio->station_name[8] = '\0';
    }
}

static void psa_rd4_extract_cd_text_field(const uint8_t *src, uint8_t max_len, char *dst, uint8_t *out_len) {
    if (max_len > PSA_RD4_CD_TEXT_MAX_LEN) max_len = PSA_RD4_CD_TEXT_MAX_LEN;
    uint8_t end = 0;
    for (uint8_t i = 0; i < max_len; i++) {
        uint8_t ch = src[i];
        if (ch == 0x00 || ch == 0x0D || ch == 0x0A) {
            break;
        }
        if ((ch >= 0x20 && ch <= 0x7E) || ch >= 0xA0) {
            dst[i] = (char)ch;
            if (ch != ' ') {
                end = (uint8_t)(i + 1);
            }
        } else {
            dst[i] = ' ';
        }
    }
    dst[end] = '\0';
    *out_len = end;
}

static psa_rd4_isotp_result_t psa_rd4_parse_0x125_payload(vehicle_radio_t *radio,
                                                          vehicle_cdc_t *cdc,
                                                          vehicle_cd_text_t *cd_text,
                                                          vehicle_cd_list_t *cd_list,
                                                          const uint8_t *buf,
                                                          uint16_t len) {
    if (!buf || len < 6) return PSA_RD4_ISOTP_NONE;

    /* CD-Text 4-track LIST window: header[0] == 0x70
     * Layout: [0x70, total_tracks, start_track, flags, 0xFF, 0x00] + N * (20B Artist + 20B Title)
     */
    if (buf[0] == 0x70) {
        if (!cd_list || len < (6 + 40)) {
            return PSA_RD4_ISOTP_NONE;
        }
        uint8_t nrec = (uint8_t)((len - 6) / 40);
        if (nrec > PSA_RD4_CD_LIST_ROWS) nrec = PSA_RD4_CD_LIST_ROWS;

        cd_list->total_tracks = buf[1];
        cd_list->start_track  = buf[2];
        cd_list->row_count    = nrec;
        cd_list->active_track = (cdc && cdc->track_num <= 0xFF) ? (uint8_t)cdc->track_num : 0;
        cd_list->valid        = true;

        for (uint8_t r = 0; r < PSA_RD4_CD_LIST_ROWS; r++) {
            if (r < nrec) {
                const uint8_t *rec = &buf[6 + ((uint16_t)r * 40)];
                psa_rd4_extract_cd_text_field(rec, 20, cd_list->rows[r].artist, &cd_list->rows[r].artist_len);
                psa_rd4_extract_cd_text_field(&rec[20], 20, cd_list->rows[r].title, &cd_list->rows[r].title_len);
            } else {
                cd_list->rows[r].artist[0]  = '\0';
                cd_list->rows[r].artist_len = 0;
                cd_list->rows[r].title[0]   = '\0';
                cd_list->rows[r].title_len  = 0;
            }
        }

        /* Backfill active track CD-Text if not yet populated (e.g. cold boot mid-track + LIST) */
        if (cd_text && !cd_text->valid && cd_list->active_track >= cd_list->start_track) {
            uint8_t idx = (uint8_t)(cd_list->active_track - cd_list->start_track);
            if (idx < nrec) {
                cd_text->track_num  = cd_list->active_track;
                cd_text->seeking    = false;
                cd_text->valid      = true;
                cd_text->artist_len = cd_list->rows[idx].artist_len;
                memcpy(cd_text->artist, cd_list->rows[idx].artist, sizeof(cd_text->artist));
                cd_text->title_len  = cd_list->rows[idx].title_len;
                memcpy(cd_text->title, cd_list->rows[idx].title, sizeof(cd_text->title));
            }
        }
        return PSA_RD4_ISOTP_CD_LIST_UPDATED;
    }

    /* FM Station List (header[0] == 0x40 or legacy): 4-byte header + N * 9B entries */
    if (!radio || len < 13) return PSA_RD4_ISOTP_NONE;

    /* Do NOT overwrite radio->band from buf[0] (0x40 is list header, not FM-AST!) */
    uint8_t num_stations = (uint8_t)((len - 4) / 9);
    if (num_stations > 6) num_stations = 6;

    for (uint8_t i = 0; i < 6; i++) {
        if (i < num_stations) {
            const uint8_t *src_entry = &buf[4 + (i * 9)];
            for (uint8_t j = 0; j < 8; j++) {
                uint8_t ch = src_entry[j];
                radio->preset_names[i][j] = (ch >= 0x20 && ch <= 0x7E) ? (char)ch : ' ';
            }
            radio->preset_names[i][8] = '\0';
        } else {
            memset(radio->preset_names[i], ' ', 8);
            radio->preset_names[i][8] = '\0';
        }
    }
    return PSA_RD4_ISOTP_RADIO_UPDATED;
}

psa_rd4_isotp_result_t psa_rd4_process_can_0x125_media(vehicle_media_t *media, psa_isotp_rx_ctx_t *isotp, const uint8_t *data, uint8_t dlc) {
    if (!media || !isotp || !data || dlc < 2) return PSA_RD4_ISOTP_NONE;

    /* Check for list dismiss / close frame: 01 00 */
    if (dlc == 2 && data[0] == 0x01 && data[1] == 0x00) {
        isotp->active = false;
        return PSA_RD4_ISOTP_NONE;
    }

    uint8_t pci = data[0] & 0xF0;

    /* Single Frame (0x0N) */
    if (pci == 0x00) {
        uint8_t len = data[0] & 0x0F;
        isotp->active = false;
        if (len >= 6 && len <= (dlc - 1)) {
            return psa_rd4_parse_0x125_payload(&media->radio, &media->cdc, &media->cd_text, &media->cd_list, &data[1], len);
        }
        return PSA_RD4_ISOTP_NONE;
    }

    /* First Frame (0x1N) */
    if (pci == 0x10) {
        uint16_t total_len = (((uint16_t)(data[0] & 0x0F)) << 8) | data[1];
        if (total_len > sizeof(isotp->buffer)) total_len = sizeof(isotp->buffer);

        uint8_t chunk_len = (dlc > 2) ? (uint8_t)(dlc - 2) : 0;
        if (chunk_len > 0) {
            memcpy(isotp->buffer, &data[2], chunk_len);
        }
        isotp->total_length    = total_len;
        isotp->received_length = chunk_len;
        isotp->next_sn         = 1;
        isotp->active          = true;

        /* Emulate MDF ISO-TP Flow Control (0x11F) when physical MDF is absent and RD4 is present */
        psa_rd4_send_isotp_fc(&media->radio, PSA_CAN_ID_EMF_FC_11F);
        return PSA_RD4_ISOTP_NONE;
    }

    /* Consecutive Frame (0x2N) */
    if (pci == 0x20 && isotp->active) {
        uint8_t sn = data[0] & 0x0F;
        if (sn == (isotp->next_sn & 0x0F)) {
            uint8_t chunk_len = (dlc > 1) ? (uint8_t)(dlc - 1) : 0;
            if (isotp->received_length + chunk_len > isotp->total_length) {
                chunk_len = (uint8_t)(isotp->total_length - isotp->received_length);
            }
            if (chunk_len > 0) {
                memcpy(&isotp->buffer[isotp->received_length], &data[1], chunk_len);
                isotp->received_length += chunk_len;
            }
            isotp->next_sn = (isotp->next_sn + 1) & 0x0F;

            /* Completed reassembly */
            if (isotp->received_length >= isotp->total_length) {
                isotp->active = false;
                return psa_rd4_parse_0x125_payload(&media->radio, &media->cdc, &media->cd_text, &media->cd_list,
                                                   isotp->buffer, isotp->total_length);
            }
        } else {
            /* Sequence error */
            isotp->active = false;
        }
    }
    return PSA_RD4_ISOTP_NONE;
}

bool psa_rd4_process_can_0x125(vehicle_radio_t *radio, psa_isotp_rx_ctx_t *isotp, const uint8_t *data, uint8_t dlc) {
    if (!radio || !isotp || !data || dlc < 2) return false;
    vehicle_media_t tmp;
    memset(&tmp, 0, sizeof(tmp));
    tmp.radio = *radio;
    psa_rd4_isotp_result_t res = psa_rd4_process_can_0x125_media(&tmp, isotp, data, dlc);
    if (res == PSA_RD4_ISOTP_RADIO_UPDATED) {
        *radio = tmp.radio;
        return true;
    }
    return false;
}

static psa_rd4_isotp_result_t psa_rd4_parse_0x0a4_payload(vehicle_radio_t *radio,
                                                          vehicle_cd_text_t *cd_text,
                                                          const uint8_t *payload,
                                                          uint16_t len,
                                                          bool is_single_frame) {
    if (!payload || len == 0) return PSA_RD4_ISOTP_NONE;

    /* CD-Text Active Track (header[0] == 0x20):
     *   - Single Frame (e.g. 20 00 00 00 00): clear while seeking
     *   - Multi-Frame (44 B): [20 00 58 <track_num>] + 20B Artist + 20B Title
     */
    if (payload[0] == 0x20) {
        if (!cd_text) return PSA_RD4_ISOTP_NONE;

        if (is_single_frame || len < 6) {
            cd_text->track_num  = (len >= 4) ? payload[3] : 0;
            cd_text->seeking    = true;
            cd_text->valid      = true;
            cd_text->artist[0]  = '\0';
            cd_text->artist_len = 0;
            cd_text->title[0]   = '\0';
            cd_text->title_len  = 0;
            return PSA_RD4_ISOTP_CD_TEXT_UPDATED;
        }

        cd_text->track_num = payload[3];
        cd_text->seeking   = false;
        cd_text->valid     = true;

        uint8_t artist_avail = (uint8_t)((len > 4) ? ((len - 4 > 20) ? 20 : (len - 4)) : 0);
        psa_rd4_extract_cd_text_field(&payload[4], artist_avail, cd_text->artist, &cd_text->artist_len);

        if (len > 24) {
            uint8_t title_avail = (uint8_t)((len - 24 > 20) ? 20 : (len - 24));
            psa_rd4_extract_cd_text_field(&payload[24], title_avail, cd_text->title, &cd_text->title_len);
        } else {
            cd_text->title[0]  = '\0';
            cd_text->title_len = 0;
        }
        return PSA_RD4_ISOTP_CD_TEXT_UPDATED;
    }

    if (!radio) return PSA_RD4_ISOTP_NONE;

    /* Strip 4-byte PSA 0x0A4 RDS RadioText header (e.g. 10 xx xx xx) if present */
    if (len > 4 && payload[0] == 0x10) {
        payload += 4;
        len -= 4;
    }
    if (len > PSA_RD4_MAX_RADIO_TEXT_LEN) len = PSA_RD4_MAX_RADIO_TEXT_LEN;

    uint8_t text_end = 0;
    for (uint16_t i = 0; i < len; i++) {
        uint8_t ch = payload[i];
        if (ch == 0x0D || ch == 0x0A) {
            break;
        }
        if (ch >= 0x20 && ch <= 0x7E) {
            radio->radio_text[i] = (char)ch;
            text_end = (uint8_t)(i + 1);
        } else {
            radio->radio_text[i] = ' ';
        }
    }
    radio->radio_text[text_end] = '\0';
    radio->radio_text_len = text_end;
    radio->indicators |= 0x04; /* RDTEXT */
    return PSA_RD4_ISOTP_RADIO_UPDATED;
}

static psa_rd4_isotp_result_t psa_rd4_process_0a4_buf(
    vehicle_media_t *media,
    uint8_t *buf, size_t buf_cap,
    uint16_t *total_length, uint16_t *received_length,
    uint8_t *next_sn, bool *active,
    const uint8_t *data, uint8_t dlc)
{
    if (!media || !buf || !data || dlc < 2) return PSA_RD4_ISOTP_NONE;

    uint8_t pci = data[0] & 0xF0;

    /* Single Frame (0x0N) */
    if (pci == 0x00) {
        uint8_t len = data[0] & 0x0F;
        *active = false;
        if (len > 0 && len <= (dlc - 1)) {
            return psa_rd4_parse_0x0a4_payload(&media->radio, &media->cd_text, &data[1], len, true);
        }
        return PSA_RD4_ISOTP_NONE;
    }

    /* First Frame (0x1N) */
    if (pci == 0x10) {
        uint16_t total_len = (((uint16_t)(data[0] & 0x0F)) << 8) | data[1];
        if (total_len > buf_cap) total_len = (uint16_t)buf_cap;

        uint8_t chunk_len = (dlc > 2) ? (uint8_t)(dlc - 2) : 0;
        if (chunk_len > total_len) chunk_len = (uint8_t)total_len;
        if (chunk_len > 0) {
            memcpy(buf, &data[2], chunk_len);
        }
        *total_length    = total_len;
        *received_length = chunk_len;
        *next_sn         = 1;
        *active          = true;

        /* Emulate MDF ISO-TP Flow Control (0x09F) when physical MDF is absent and RD4 is present */
        psa_rd4_send_isotp_fc(&media->radio, PSA_CAN_ID_EMF_FC_09F);
        return PSA_RD4_ISOTP_NONE;
    }

    /* Consecutive Frame (0x2N) */
    if (pci == 0x20 && *active) {
        uint8_t sn = data[0] & 0x0F;
        if (sn == (*next_sn & 0x0F)) {
            uint8_t chunk_len = (dlc > 1) ? (uint8_t)(dlc - 1) : 0;
            if (*received_length + chunk_len > *total_length) {
                chunk_len = (uint8_t)(*total_length - *received_length);
            }
            if (chunk_len > 0) {
                memcpy(&buf[*received_length], &data[1], chunk_len);
                *received_length += chunk_len;
            }
            *next_sn = (*next_sn + 1) & 0x0F;

            /* Completed reassembly */
            if (*received_length >= *total_length) {
                *active = false;
                return psa_rd4_parse_0x0a4_payload(&media->radio, &media->cd_text,
                                                   buf, *total_length, false);
            }
        } else {
            /* Sequence error */
            *active = false;
        }
    }
    return PSA_RD4_ISOTP_NONE;
}

psa_rd4_isotp_result_t psa_rd4_process_can_0x0a4_media(vehicle_media_t *media, psa_isotp_rx_ctx_t *isotp, const uint8_t *data, uint8_t dlc) {
    if (!isotp) return PSA_RD4_ISOTP_NONE;
    return psa_rd4_process_0a4_buf(media, isotp->buffer, sizeof(isotp->buffer),
                                   &isotp->total_length, &isotp->received_length,
                                   &isotp->next_sn, &isotp->active, data, dlc);
}

bool psa_rd4_process_can_0x0a4(vehicle_radio_t *radio, psa_isotp_rx_ctx_t *isotp, const uint8_t *data, uint8_t dlc) {
    if (!radio || !isotp || !data || dlc < 2) return false;
    vehicle_media_t tmp;
    memset(&tmp, 0, sizeof(tmp));
    tmp.radio = *radio;
    psa_rd4_isotp_result_t res = psa_rd4_process_can_0x0a4_media(&tmp, isotp, data, dlc);
    if (res == PSA_RD4_ISOTP_RADIO_UPDATED) {
        *radio = tmp.radio;
        return true;
    }
    return false;
}

bool psa_rd4_process_can_0x325(vehicle_cdc_t *cdc, const uint8_t *data, uint8_t dlc) {
    if (!cdc || !data || dlc < 2) return false;

    /* CAN 0x325: Internal CD Drive Mechanism & Disc Presence (DLC: 3)
     * Byte 0: Mechanism status (0x00 = Idle/Normal, 0x80 = Tray/Disc active)
     * Byte 1: Disc presence (0x03 = Disc Loaded/Present, 0x00 = Ejected/Empty)
     * For internal in-dash CD, OEM Canbox keeps active_disc = 0x00, discs_loaded_mask = 0x00.
     */
    if (data[1] == 0x00) {
        s_cd_disc_present = false;
        cdc->play_status = 0x0C; /* Eject */
    } else {
        s_cd_disc_present = true;
    }
    return true;
}

bool psa_rd4_process_can_0x365(vehicle_cdc_t *cdc, const uint8_t *data, uint8_t dlc) {
    if (!cdc || !data || dlc < 1) return false;

    /* Ignore uninitialized / empty drive sentinel frames (e.g. FF FF FF ...) */
    if (data[0] == 0xFF) return false;

    /* CAN 0x365: Internal CD Disc Info (DLC: 5)
     * Byte 0: Total tracks on disc (1..99)
     * Byte 1: CD Format / Mechanism (0x26)
     * Byte 2: Disc attributes (0x00 = Data, 0x02 = CD-DA Audio)
     */
    cdc->total_tracks = data[0];
    if (dlc >= 3 && data[2] == 0x00) {
        cdc->disc_format = 0x01; /* MP3 */
    } else {
        cdc->disc_format = 0x00; /* CD-DA */
    }
    cdc->active_disc = 0x00;
    cdc->discs_loaded_mask = 0x00;
    return true;
}

bool psa_rd4_process_can_0x3a5(vehicle_cdc_t *cdc, const uint8_t *data, uint8_t dlc) {
    if (!cdc || !data || dlc < 5) return false;

    /* Ignore uninitialized / empty drive sentinel frames (e.g. FF FF FF FF 7F 00) */
    if (data[0] == 0xFF || data[2] == 0xFF) return false;

    /* CAN 0x3A5: Internal CD Track & Playback Telemetry (DLC: 6)
     * Byte 0: Current track number (1..99)
     * Byte 1: Track index / sub-index
     * Byte 2: Drive status & modes (e.g. 0x19, 0x1E = Normal Play, 0x25 = Fast Forward/Seeking, 0x01 = Pause)
     * Byte 3: Elapsed minutes (0..59)
     * Byte 4: Elapsed seconds (0..59)
     * Byte 5: Reserved (0x00)
     */
    cdc->track_num   = data[0];
    cdc->elapsed_min = data[3];
    cdc->elapsed_sec = data[4];

    /* Drive status (Byte 2) */
    uint8_t raw_status = data[2];
    if (raw_status == 0x01) {
        s_cd_disc_present = true;
        cdc->play_status = 0x01; /* Pause */
    } else if (raw_status == 0x00) {
        /* Only set Stop (0x06) if disc is present; if 0x325 reported Eject (0x0C), keep 0x0C */
        if (s_cd_disc_present) {
            cdc->play_status = 0x06; /* Stop */
        }
    } else if (raw_status == 0x25) {
        s_cd_disc_present = true;
        cdc->play_status = 0x02; /* Fast Forward / Seeking playback */
    } else {
        s_cd_disc_present = true;
        cdc->play_status = 0x02; /* Play (0x19, 0x1E, etc. all map to 0x02 Play) */
    }

    /* Mode flags (Repeat, Random, Scan)
     * Bit 7: Scan, Bit 6: Disc Scan, Bit 5: Repeat Track (0x20), Bit 4: Repeat Disc (0x10), Bit 3: Random (0x08)
     * In OEM captures, standard in-dash playback sends play_modes = 0x00.
     */
    cdc->play_modes = 0x00;

    /* Single in-dash CD drive: active disc and magazine loaded mask are 0x00 */
    cdc->active_disc = 0x00;
    cdc->discs_loaded_mask = 0x00;
    return true;
}

bool psa_rd4_process_can_0x3a6(vehicle_cdc_t *cdc, const uint8_t *data, uint8_t dlc) {
    if (!cdc || !data || dlc < 7) return false;

    cdc->active_disc       = data[1];
    cdc->track_num         = data[2];
    cdc->total_tracks      = data[3];
    cdc->elapsed_min       = data[4];
    cdc->elapsed_sec       = data[5];
    cdc->play_modes        = data[6];

    /* Disc slot bitmask */
    if (cdc->active_disc >= 1 && cdc->active_disc <= 6) {
        cdc->discs_loaded_mask |= (uint8_t)(1 << (cdc->active_disc - 1));
        cdc->play_status = 0x02; /* Play (Hiworld wire code 0x02 = Play) */
    } else {
        cdc->play_status = 0x06; /* Stop (Hiworld wire code 0x06 = Stop) */
    }
    cdc->disc_format = 0x00;
    return true;
}

void psa_rd4_decode_frame(const can_frame_t *frame, vehicle_state_t *state) {
    if (!frame || !state) return;

    switch (frame->id) {
        case PSA_CAN_ID_ETAT_AUTORADIO:
            psa_rd4_process_can_0x165(&state->media.radio, frame->data, frame->dlc);
            state->dirty.radio = true;
            break;
        case PSA_CAN_ID_RD4_VOLUME:
            /* Ignore uninitialized 1A5#00 reset frame broadcast while RD4 is powered off/rebooting */
            if (state->media.radio.present &&
                (state->media.radio.power_status == 0 || state->media.radio.sleep) &&
                frame->dlc >= 1 && frame->data[0] == 0x00) {
                break;
            }
            if (psa_decode_rd4_volume_0x1a5(frame->data, frame->dlc, &state->audio)) {
                state->dirty.audio = true;
            }
            break;
        case PSA_CAN_ID_RD4_AUDIO_SETTINGS: {
            /* Ignore transient 0x1E5 frames while RD4 is powered off or in sleep/reset */
            if (state->media.radio.present &&
                (state->media.radio.power_status == 0 || state->media.radio.sleep)) {
                break;
            }
            bool was_dsp_active = (state->audio.valid && state->audio.active_mode >= 2);
            if (psa_decode_rd4_audio_settings_0x1e5(frame->data, frame->dlc, &state->audio)) {
                state->dirty.audio = true;
            }
            bool is_dsp_active = (state->audio.valid && state->audio.active_mode >= 2);
            if (is_dsp_active != was_dsp_active) {
                psa_car_config_notify_audio_menu(is_dsp_active);
            }
            break;
        }
        case PSA_CAN_ID_STATION_LIST_125: {
            bool prev_cd_text_valid = state->media.cd_text.valid;
            psa_rd4_isotp_result_t res = psa_rd4_process_can_0x125_media(&state->media, &s_rd4_list_isotp_ctx, frame->data, frame->dlc);
            if (res == PSA_RD4_ISOTP_RADIO_UPDATED) {
                state->dirty.radio_preset = true;
                state->dirty.radio = true;
            } else if (res == PSA_RD4_ISOTP_CD_LIST_UPDATED) {
                state->dirty.cd_list = true;
                if (!prev_cd_text_valid && state->media.cd_text.valid) {
                    state->dirty.cd_text = true;
                }
            }
            break;
        }
        case PSA_CAN_ID_ETAT_TUNER: {
            uint16_t prev_freqs[6];
            memcpy(prev_freqs, state->media.radio.preset_freqs, sizeof(prev_freqs));
            uint8_t prev_text_len = state->media.radio.radio_text_len;

            psa_rd4_process_can_0x225(&state->media.radio, frame->data, frame->dlc);
            state->dirty.radio = true;

            if (memcmp(prev_freqs, state->media.radio.preset_freqs, sizeof(prev_freqs)) != 0) {
                state->dirty.radio_preset = true;
            }
            if (prev_text_len != state->media.radio.radio_text_len) {
                state->dirty.radio_text = true;
            }
            break;
        }
        case PSA_CAN_ID_INFO_TUNER:
            psa_rd4_process_can_0x265(&state->media.radio, frame->data, frame->dlc);
            state->dirty.radio = true;
            break;
        case PSA_CAN_ID_NOM_STATION:
            psa_rd4_process_can_0x2a5(&state->media.radio, frame->data, frame->dlc);
            state->dirty.radio = true;
            break;
        case PSA_CAN_ID_TEXTE_RADIO: {
            psa_rd4_isotp_result_t res = psa_rd4_process_0a4_buf(
                &state->media, s_rd4_0a4_isotp.buffer, sizeof(s_rd4_0a4_isotp.buffer),
                &s_rd4_0a4_isotp.total_length, &s_rd4_0a4_isotp.received_length,
                &s_rd4_0a4_isotp.next_sn, &s_rd4_0a4_isotp.active,
                frame->data, frame->dlc);
            if (res == PSA_RD4_ISOTP_RADIO_UPDATED) {
                state->dirty.radio_text = true;
            } else if (res == PSA_RD4_ISOTP_CD_TEXT_UPDATED) {
                state->dirty.cd_text = true;
            }
            break;
        }
        case PSA_CAN_ID_CD_TRAY_325:
            /* Ignore 325#000000 reset frames emitted while RD4 is powered off/rebooting,
             * and ignore internal CD frames while external CD Changer (0x31) is active */
            if (state->media.radio.present &&
                (state->media.radio.power_status == 0 || state->media.radio.sleep ||
                 state->media.radio.source_mode == 0x31)) {
                break;
            }
            if (psa_rd4_process_can_0x325(&state->media.cdc, frame->data, frame->dlc)) {
                state->dirty.cdc = true;
            }
            break;
        case PSA_CAN_ID_CD_DISC_INFO_365:
            if (state->media.radio.present && state->media.radio.source_mode == 0x31) {
                break;
            }
            if (psa_rd4_process_can_0x365(&state->media.cdc, frame->data, frame->dlc)) {
                state->dirty.cdc = true;
            }
            break;
        case PSA_CAN_ID_CD_PLAY_3A5:
            if (state->media.radio.present && state->media.radio.source_mode == 0x31) {
                break;
            }
            if (psa_rd4_process_can_0x3a5(&state->media.cdc, frame->data, frame->dlc)) {
                state->dirty.cdc = true;
            }
            break;
        case PSA_CAN_ID_CD_CHANGER:
            /* Ignore external CDC frames when internal CD (0x20 / 0x30) is active */
            if (state->media.radio.present &&
                (state->media.radio.source_mode == 0x20 || state->media.radio.source_mode == 0x30)) {
                break;
            }
            if (psa_rd4_process_can_0x3a6(&state->media.cdc, frame->data, frame->dlc)) {
                state->dirty.cdc = true;
            }
            break;
        default:
            break;
    }
}


#endif /* CANBOX_HAS_PROFILE_PSA */
