#include "core/can_sniffer.h"
#include "core/canbox_config.h"

#if CANBOX_ENABLE_SNIFFER

#include "protocols/hu_protocol.h"
#include "hal/hal_gpio.h"
#include <string.h>

/* Flags packed into upper nibble of sniffer_entry_t.dlc_flags */
#define SNIFFER_DLC_MASK        0x0Fu
#define SNIFFER_FLAG_USED       0x10u
#define SNIFFER_FLAG_INIT_SENT  0x20u
#define SNIFFER_FLAG_DIRTY      0x40u
#define SNIFFER_FLAG_BURST_OK   0x80u

/* Wire overhead for 0xD1 frame: 5A A5 <len> D1 <subtype> ... <cs> = 6 bytes */
#define SNIFFER_WIRE_OVERHEAD       6u
#define SNIFFER_FINISHED_WIRE_LEN   9u
#define SNIFFER_MAX_RECORD_PAYLOAD  (SNIFFER_MAX_BATCH_PAYLOAD - 1u)
#define SNIFFER_TX_RESERVE_SLOTS    4u
#define SNIFFER_BURST_QUIET_MS      500u
#define SNIFFER_BURST_GAP_MS        35u
#define SNIFFER_SUMMARY_FAILSAFE_MS 5000u

typedef enum {
    SNIFFER_STATE_IDLE = 0,
    SNIFFER_STATE_RUNNING,
    SNIFFER_STATE_SUMMARY_FLUSH,
} sniffer_state_t;

typedef struct {
    uint16_t can_id;
    uint16_t last_rx_dt_ms;
    uint16_t last_emit_dt_ms;
    uint16_t repeat_count;
    uint8_t  dlc_flags;
    uint8_t  period_10ms;
    uint8_t  last_data[8];
} sniffer_entry_t;

typedef struct {
    uint16_t dt_ms;
    uint16_t id_flags_dlc;
    uint16_t prev_repeat_count;
    uint8_t  period_10ms;
    uint8_t  dlc;
    uint8_t  data[8];
} sniffer_event_t;

static sniffer_state_t s_sniffer_state = SNIFFER_STATE_IDLE;
static uint32_t        s_start_ms = 0;
static uint32_t        s_stop_ms = 0;
static uint32_t        s_last_poll_ms = 0;
static uint16_t        s_stop_dt_ms = 0;
static uint16_t        s_min_delta_ms = SNIFFER_DEFAULT_MIN_DELTA_MS;
static uint16_t        s_dropped_events = 0;
static uint8_t         s_duration_s = SNIFFER_MAX_DURATION_S;
static uint8_t         s_uart_budget = SNIFFER_UART_BURST_CAP;

static sniffer_entry_t s_id_table[SNIFFER_MAX_IDS];
static uint8_t         s_num_ids = 0;
static uint8_t         s_summary_idx = 0;
static uint8_t         s_dirty_cursor = 0;

static sniffer_event_t s_event_queue[SNIFFER_EVENT_QUEUE_SIZE];
static uint8_t         s_queue_head = 0;
static uint8_t         s_queue_tail = 0;
static uint8_t         s_queue_count = 0;

static int find_id_entry(uint16_t can_id) {
    for (uint8_t i = 0; i < s_num_ids; i++) {
        if ((s_id_table[i].dlc_flags & SNIFFER_FLAG_USED) &&
            s_id_table[i].can_id == can_id) {
            return (int)i;
        }
    }
    return -1;
}

static bool enqueue_event(const sniffer_event_t *ev) {
    if (s_queue_count >= SNIFFER_EVENT_QUEUE_SIZE) {
        if (s_dropped_events < 0xFFFFu) {
            s_dropped_events++;
        }
        return false;
    }
    s_event_queue[s_queue_tail] = *ev;
    s_queue_tail = (uint8_t)((s_queue_tail + 1u) % SNIFFER_EVENT_QUEUE_SIZE);
    s_queue_count++;
    return true;
}

static bool dequeue_event(sniffer_event_t *ev) {
    if (s_queue_count == 0) {
        return false;
    }
    *ev = s_event_queue[s_queue_head];
    s_queue_head = (uint8_t)((s_queue_head + 1u) % SNIFFER_EVENT_QUEUE_SIZE);
    s_queue_count--;
    return true;
}

static size_t pack_record(uint8_t *dst, uint16_t dt_ms, uint16_t id_flags_dlc,
                          uint16_t prev_repeat, uint8_t period_10ms,
                          uint8_t dlc, const uint8_t *data) {
    dst[0] = (uint8_t)(dt_ms & 0xFFu);
    dst[1] = (uint8_t)((dt_ms >> 8) & 0xFFu);
    dst[2] = (uint8_t)(id_flags_dlc & 0xFFu);
    dst[3] = (uint8_t)((id_flags_dlc >> 8) & 0xFFu);
    dst[4] = (uint8_t)(prev_repeat & 0xFFu);
    dst[5] = (uint8_t)((prev_repeat >> 8) & 0xFFu);
    dst[6] = period_10ms;
    if (dlc > 0 && data != NULL) {
        memcpy(&dst[7], data, dlc);
    }
    return (size_t)(7u + dlc);
}

static bool has_unsent_init(void) {
    for (uint8_t i = 0; i < s_num_ids; i++) {
        uint8_t df = s_id_table[i].dlc_flags;
        if ((df & SNIFFER_FLAG_USED) && !(df & SNIFFER_FLAG_INIT_SENT)) {
            return true;
        }
    }
    return false;
}

static void refill_uart_budget(uint32_t now_ms) {
    uint32_t dt = (now_ms >= s_last_poll_ms) ? (now_ms - s_last_poll_ms) : 0u;
    if (dt >= 10u) {
        uint32_t ticks = dt / 10u;
        if (ticks > 10u) {
            ticks = 10u;
        }
        uint32_t add = ticks * SNIFFER_UART_BYTES_PER_10MS;
        uint32_t next = (uint32_t)s_uart_budget + add;
        s_uart_budget = (next > SNIFFER_UART_BURST_CAP) ? SNIFFER_UART_BURST_CAP : (uint8_t)next;
        s_last_poll_ms = now_ms;
    }
}

static void emit_sniffer_frame(uint8_t subtype, const uint8_t *payload, size_t len) {
    hu_protocol_send_sniffer_packet(subtype, payload, len);
    size_t wire_len = len + SNIFFER_WIRE_OVERHEAD;
    if (wire_len >= s_uart_budget) {
        s_uart_budget = 0;
    } else {
        s_uart_budget = (uint8_t)(s_uart_budget - wire_len);
    }
}

static void emit_finished_and_idle(void) {
    uint8_t fin_buf[3];
    fin_buf[0] = s_num_ids;
    fin_buf[1] = (uint8_t)(s_dropped_events & 0xFFu);
    fin_buf[2] = (uint8_t)((s_dropped_events >> 8) & 0xFFu);
    emit_sniffer_frame(SNIFFER_SUBTYPE_FINISHED, fin_buf, sizeof(fin_buf));
    s_sniffer_state = SNIFFER_STATE_IDLE;
}

void can_sniffer_init(void) {
    s_sniffer_state = SNIFFER_STATE_IDLE;
    s_start_ms = 0;
    s_stop_ms = 0;
    s_last_poll_ms = 0;
    s_stop_dt_ms = 0;
    s_min_delta_ms = SNIFFER_DEFAULT_MIN_DELTA_MS;
    s_duration_s = SNIFFER_MAX_DURATION_S;
    s_dropped_events = 0;
    s_uart_budget = SNIFFER_UART_BURST_CAP;
    s_num_ids = 0;
    s_summary_idx = 0;
    s_dirty_cursor = 0;
    s_queue_head = 0;
    s_queue_tail = 0;
    s_queue_count = 0;
    memset(s_id_table, 0, sizeof(s_id_table));
}

void can_sniffer_set_min_delta_interval_ms(uint16_t interval_ms) {
    s_min_delta_ms = interval_ms;
}

void can_sniffer_start(uint8_t mode, uint8_t duration_s, uint32_t now_ms) {
    (void)mode;
    /* Hard ceiling: sniffer must never run for more than 30 seconds */
    if (duration_s == 0 || duration_s > SNIFFER_MAX_DURATION_S) {
        duration_s = SNIFFER_MAX_DURATION_S;
    }
    s_duration_s = duration_s;
    s_start_ms = now_ms;
    s_stop_ms = 0;
    s_last_poll_ms = now_ms;
    s_stop_dt_ms = 0;
    s_dropped_events = 0;
    s_uart_budget = SNIFFER_UART_BURST_CAP;
    s_num_ids = 0;
    s_summary_idx = 0;
    s_dirty_cursor = 0;
    s_queue_head = 0;
    s_queue_tail = 0;
    s_queue_count = 0;
    memset(s_id_table, 0, sizeof(s_id_table));
    s_sniffer_state = SNIFFER_STATE_RUNNING;
    hal_gpio_write(GPIO_PIN_HEADUNIT_POWER, true);
}

void can_sniffer_stop(uint32_t now_ms) {
    if (s_sniffer_state == SNIFFER_STATE_RUNNING) {
        uint32_t elapsed = (now_ms >= s_start_ms) ? (now_ms - s_start_ms) : 0u;
        s_stop_ms = now_ms;
        s_stop_dt_ms = (elapsed > 60000u) ? 60000u : (uint16_t)elapsed;
        s_summary_idx = 0;
        s_sniffer_state = SNIFFER_STATE_SUMMARY_FLUSH;
    }
}

void can_sniffer_abort(uint32_t now_ms) {
    (void)now_ms;
    if (s_sniffer_state != SNIFFER_STATE_IDLE) {
        emit_finished_and_idle();
    }
}

bool can_sniffer_is_active(void) {
    return (s_sniffer_state != SNIFFER_STATE_IDLE);
}

void can_sniffer_on_can_frame(const can_frame_t *frame, bool is_tx, uint32_t now_ms) {
    if (s_sniffer_state != SNIFFER_STATE_RUNNING || !frame) {
        return;
    }

    uint32_t elapsed = (now_ms >= s_start_ms) ? (now_ms - s_start_ms) : 0u;
    uint16_t dt_ms = (elapsed > 60000u) ? 60000u : (uint16_t)elapsed;
    uint8_t dlc = (frame->dlc > 8u) ? 8u : frame->dlc;

    if (is_tx) {
        sniffer_event_t ev;
        ev.dt_ms = dt_ms;
        ev.id_flags_dlc = (uint16_t)((frame->id & 0x07FFu) |
                                     ((uint16_t)(dlc & 0x0Fu) << 11) |
                                     0x8000u);
        ev.prev_repeat_count = 0;
        ev.period_10ms = 0;
        ev.dlc = dlc;
        if (dlc > 0) {
            memcpy(ev.data, frame->data, dlc);
        }
        enqueue_event(&ev);
        return;
    }

    /* Incoming CAN RX from vehicle */
    uint16_t can_id = (uint16_t)(frame->id & 0x07FFu);
    int idx = find_id_entry(can_id);

    if (idx < 0) {
        /* Discovery of new CAN ID: tracked directly in s_id_table with INIT_SENT=0
         * so INIT can never be silently lost to event queue overflow. */
        if (s_num_ids >= SNIFFER_MAX_IDS) {
            if (s_dropped_events < 0xFFFFu) {
                s_dropped_events++;
            }
            return;
        }

        uint8_t new_idx = s_num_ids++;
        sniffer_entry_t *entry = &s_id_table[new_idx];
        entry->can_id = can_id;
        entry->dlc_flags = (uint8_t)(dlc | SNIFFER_FLAG_USED | SNIFFER_FLAG_BURST_OK);
        if (dlc > 0) {
            memcpy(entry->last_data, frame->data, dlc);
        }
        entry->last_rx_dt_ms = dt_ms;
        entry->last_emit_dt_ms = dt_ms;
        entry->repeat_count = 0;
        entry->period_10ms = 0;
        return;
    }

    sniffer_entry_t *entry = &s_id_table[idx];
    uint32_t delta_ms = (dt_ms >= entry->last_rx_dt_ms) ? (uint32_t)(dt_ms - entry->last_rx_dt_ms) : 0u;
    uint32_t interval_10ms = (delta_ms + 5u) / 10u;
    if (interval_10ms > 255u) {
        interval_10ms = 255u;
    }
    if (interval_10ms == 0u && delta_ms > 0u) {
        interval_10ms = 1u;
    }

    if (entry->period_10ms == 0u) {
        entry->period_10ms = (uint8_t)interval_10ms;
    } else if (interval_10ms > 0u) {
        entry->period_10ms = (uint8_t)(((uint16_t)entry->period_10ms * 3u + interval_10ms + 2u) / 4u);
    }

    uint8_t prev_dlc = (uint8_t)(entry->dlc_flags & SNIFFER_DLC_MASK);
    bool changed = (prev_dlc != dlc) ||
                   (dlc > 0 && memcmp(entry->last_data, frame->data, dlc) != 0);

    if (!changed) {
        if (entry->repeat_count < 0xFFFFu) {
            entry->repeat_count++;
        }
        entry->last_rx_dt_ms = dt_ms;
        if (delta_ms >= SNIFFER_BURST_QUIET_MS) {
            entry->dlc_flags |= SNIFFER_FLAG_BURST_OK;
        }
        return;
    }

    /* Payload changed: check for quiet-then-burst (e.g. ISO-TP 0x0A4 CD-Text) */
    if (delta_ms >= SNIFFER_BURST_QUIET_MS) {
        entry->dlc_flags |= SNIFFER_FLAG_BURST_OK;
    }

    bool init_sent = (entry->dlc_flags & SNIFFER_FLAG_INIT_SENT) != 0u;
    bool burst_ok  = (entry->dlc_flags & SNIFFER_FLAG_BURST_OK) != 0u;

    /* Preserve back-to-back ISO-TP multi-frame bursts (e.g. 0x0A4) without coalescing
     * while reserving SNIFFER_TX_RESERVE_SLOTS in s_event_queue for CAN_TX frames. */
    if (burst_ok && delta_ms < SNIFFER_BURST_GAP_MS &&
        s_queue_count < (SNIFFER_EVENT_QUEUE_SIZE - SNIFFER_TX_RESERVE_SLOTS)) {
        if (!init_sent) {
            /* Push the unsent First Frame into the event queue before overwriting */
            sniffer_event_t init_ev;
            init_ev.dt_ms = entry->last_rx_dt_ms;
            init_ev.id_flags_dlc = (uint16_t)(can_id | ((uint16_t)prev_dlc << 11));
            init_ev.prev_repeat_count = 0;
            init_ev.period_10ms = 0;
            init_ev.dlc = prev_dlc;
            if (prev_dlc > 0) {
                memcpy(init_ev.data, entry->last_data, prev_dlc);
            }
            if (enqueue_event(&init_ev)) {
                entry->dlc_flags |= SNIFFER_FLAG_INIT_SENT;
                entry->last_emit_dt_ms = entry->last_rx_dt_ms;
                entry->repeat_count = 0;
                init_sent = true;
            }
        }
        if (init_sent) {
            sniffer_event_t ev;
            ev.dt_ms = dt_ms;
            ev.id_flags_dlc = (uint16_t)(can_id | ((uint16_t)dlc << 11));
            ev.prev_repeat_count = entry->repeat_count;
            ev.period_10ms = entry->period_10ms;
            ev.dlc = dlc;
            if (dlc > 0) {
                memcpy(ev.data, frame->data, dlc);
            }
            if (enqueue_event(&ev)) {
                entry->dlc_flags = (uint8_t)((entry->dlc_flags & ~SNIFFER_DLC_MASK) | dlc);
                entry->dlc_flags &= (uint8_t)~SNIFFER_FLAG_DIRTY;
                if (dlc > 0) {
                    memcpy(entry->last_data, frame->data, dlc);
                }
                entry->last_rx_dt_ms = dt_ms;
                entry->last_emit_dt_ms = dt_ms;
                entry->repeat_count = 0;
                return;
            }
        }
    } else if (delta_ms < SNIFFER_BURST_QUIET_MS) {
        /* Continuous periodic churn (e.g. 0x0B6 @ 50ms, 0x10B @ 100ms): disable burst bypass */
        entry->dlc_flags &= (uint8_t)~SNIFFER_FLAG_BURST_OK;
    }

    /* Update entry in place and mark DIRTY (coalesces rapid high-churn updates cleanly) */
    entry->dlc_flags = (uint8_t)((entry->dlc_flags & ~SNIFFER_DLC_MASK) | dlc);
    if (dlc > 0) {
        memcpy(entry->last_data, frame->data, dlc);
    }
    entry->last_rx_dt_ms = dt_ms;
    if (init_sent) {
        entry->dlc_flags |= SNIFFER_FLAG_DIRTY;
    }
}

void can_sniffer_poll_10ms(uint32_t now_ms) {
    if (s_sniffer_state == SNIFFER_STATE_IDLE) {
        return;
    }

    uint32_t elapsed_ms = (now_ms >= s_start_ms) ? (now_ms - s_start_ms) : 0u;

    /* Hard ceiling: automatically trigger stop when duration expires regardless of HU */
    if (s_sniffer_state == SNIFFER_STATE_RUNNING) {
        if (elapsed_ms >= ((uint32_t)s_duration_s * 1000u)) {
            can_sniffer_stop(now_ms);
        }
    }

    refill_uart_budget(now_ms);

    /* Failsafe timeout: force finish if summary flush stalls > 5s past stop */
    if (s_sniffer_state == SNIFFER_STATE_SUMMARY_FLUSH) {
        uint32_t stop_elapsed = (now_ms >= s_stop_ms) ? (now_ms - s_stop_ms) : 0u;
        if (stop_elapsed >= SNIFFER_SUMMARY_FAILSAFE_MS) {
            emit_finished_and_idle();
            return;
        }
    }

    if (s_uart_budget <= SNIFFER_WIRE_OVERHEAD) {
        return;
    }

    size_t max_payload = s_uart_budget - SNIFFER_WIRE_OVERHEAD;
    if (max_payload > SNIFFER_MAX_RECORD_PAYLOAD) {
        max_payload = SNIFFER_MAX_RECORD_PAYLOAD;
    }

    uint8_t record_buf[SNIFFER_MAX_BATCH_PAYLOAD];
    size_t packed_len = 0;

    /* Priority 1 (RUNNING only): Drain unsent INIT entries (zero-drop guarantee for first-seen IDs).
     * Once in SUMMARY_FLUSH, Priority 4 emits every tracked ID in s_id_table as SUMMARY. */
    if (s_sniffer_state == SNIFFER_STATE_RUNNING && has_unsent_init()) {
        size_t pending_init_bytes = 0;
        for (uint8_t i = 0; i < s_num_ids; i++) {
            uint8_t df = s_id_table[i].dlc_flags;
            if ((df & SNIFFER_FLAG_USED) && !(df & SNIFFER_FLAG_INIT_SENT)) {
                pending_init_bytes += (size_t)(7u + (df & SNIFFER_DLC_MASK));
            }
        }
        /* Wait until a 3-record batch (51 wire bytes) fits if multiple batches remain */
        if (pending_init_bytes > max_payload && s_uart_budget < 51u) {
            return;
        }

        for (uint8_t i = 0; i < s_num_ids; i++) {
            sniffer_entry_t *entry = &s_id_table[i];
            if (!(entry->dlc_flags & SNIFFER_FLAG_USED) ||
                (entry->dlc_flags & SNIFFER_FLAG_INIT_SENT)) {
                continue;
            }
            uint8_t dlc = (uint8_t)(entry->dlc_flags & SNIFFER_DLC_MASK);
            size_t rec_size = (size_t)(7u + dlc);
            if (packed_len + rec_size > max_payload) {
                break;
            }
            uint16_t id_flags_dlc = (uint16_t)((entry->can_id & 0x07FFu) |
                                               ((uint16_t)dlc << 11));
            packed_len += pack_record(&record_buf[packed_len],
                                      entry->last_rx_dt_ms,
                                      id_flags_dlc,
                                      0u,
                                      entry->period_10ms,
                                      dlc,
                                      entry->last_data);
            entry->dlc_flags |= SNIFFER_FLAG_INIT_SENT;
            entry->dlc_flags &= (uint8_t)~SNIFFER_FLAG_DIRTY;
            entry->last_emit_dt_ms = entry->last_rx_dt_ms;
            entry->repeat_count = 0;
        }

        if (packed_len > 0) {
            emit_sniffer_frame(SNIFFER_SUBTYPE_LIVE, record_buf, packed_len);
            return;
        }
    }

    /* Priority 2: Drain queued CAN_TX and unthrottled ISO-TP burst events */
    if (s_queue_count > 0) {
        while (s_queue_count > 0) {
            sniffer_event_t *head_ev = &s_event_queue[s_queue_head];
            size_t rec_size = (size_t)(7u + head_ev->dlc);
            if (packed_len + rec_size > max_payload) {
                break;
            }
            sniffer_event_t ev;
            dequeue_event(&ev);
            packed_len += pack_record(&record_buf[packed_len],
                                      ev.dt_ms,
                                      ev.id_flags_dlc,
                                      ev.prev_repeat_count,
                                      ev.period_10ms,
                                      ev.dlc,
                                      ev.data);
        }

        if (packed_len > 0) {
            emit_sniffer_frame(SNIFFER_SUBTYPE_LIVE, record_buf, packed_len);
            return;
        }
    }

    /* Priority 3 (RUNNING only): Drain rate-limited DIRTY entries round-robin */
    if (s_sniffer_state == SNIFFER_STATE_RUNNING && s_num_ids > 0) {
        uint16_t now_dt_ms = (elapsed_ms > 60000u) ? 60000u : (uint16_t)elapsed_ms;
        uint8_t checked = 0;
        uint8_t idx = (s_dirty_cursor < s_num_ids) ? s_dirty_cursor : 0u;

        while (checked < s_num_ids) {
            sniffer_entry_t *entry = &s_id_table[idx];
            if ((entry->dlc_flags & (SNIFFER_FLAG_USED | SNIFFER_FLAG_INIT_SENT | SNIFFER_FLAG_DIRTY)) ==
                (SNIFFER_FLAG_USED | SNIFFER_FLAG_INIT_SENT | SNIFFER_FLAG_DIRTY)) {
                uint16_t since_emit = (now_dt_ms >= entry->last_emit_dt_ms)
                                          ? (uint16_t)(now_dt_ms - entry->last_emit_dt_ms)
                                          : s_min_delta_ms;
                if (since_emit >= s_min_delta_ms) {
                    uint8_t dlc = (uint8_t)(entry->dlc_flags & SNIFFER_DLC_MASK);
                    size_t rec_size = (size_t)(7u + dlc);
                    if (packed_len + rec_size > max_payload) {
                        break;
                    }
                    uint16_t id_flags_dlc = (uint16_t)((entry->can_id & 0x07FFu) |
                                                       ((uint16_t)dlc << 11));
                    packed_len += pack_record(&record_buf[packed_len],
                                              entry->last_rx_dt_ms,
                                              id_flags_dlc,
                                              entry->repeat_count,
                                              entry->period_10ms,
                                              dlc,
                                              entry->last_data);
                    entry->dlc_flags &= (uint8_t)~SNIFFER_FLAG_DIRTY;
                    entry->last_emit_dt_ms = now_dt_ms;
                    entry->repeat_count = 0;
                }
            }
            idx = (uint8_t)((idx + 1u) % s_num_ids);
            checked++;
        }
        s_dirty_cursor = idx;

        if (packed_len > 0) {
            emit_sniffer_frame(SNIFFER_SUBTYPE_LIVE, record_buf, packed_len);
            return;
        }
    }

    /* Priority 4 (SUMMARY_FLUSH): Paced flush of all tracked IDs, then FINISHED marker */
    if (s_sniffer_state == SNIFFER_STATE_SUMMARY_FLUSH && s_queue_count == 0) {
        if (s_summary_idx < s_num_ids) {
            size_t rem_bytes = 0;
            for (uint8_t i = s_summary_idx; i < s_num_ids; i++) {
                rem_bytes += (size_t)(7u + (s_id_table[i].dlc_flags & SNIFFER_DLC_MASK));
            }
            /* Wait until a 3-record batch (51 wire bytes) fits if more than one batch remains */
            if (rem_bytes > max_payload && s_uart_budget < 51u) {
                return;
            }

            while (s_summary_idx < s_num_ids) {
                sniffer_entry_t *entry = &s_id_table[s_summary_idx];
                uint8_t dlc = (uint8_t)(entry->dlc_flags & SNIFFER_DLC_MASK);
                size_t rec_size = (size_t)(7u + dlc);
                if (packed_len + rec_size > max_payload) {
                    break;
                }

                uint16_t id_flags_dlc = (uint16_t)((entry->can_id & 0x07FFu) |
                                                   ((uint16_t)dlc << 11));
                packed_len += pack_record(&record_buf[packed_len],
                                          s_stop_dt_ms,
                                          id_flags_dlc,
                                          entry->repeat_count,
                                          entry->period_10ms,
                                          dlc,
                                          entry->last_data);
                s_summary_idx++;
            }

            if (packed_len > 0) {
                emit_sniffer_frame(SNIFFER_SUBTYPE_SUMMARY, record_buf, packed_len);
                return;
            }
        } else if (s_uart_budget >= SNIFFER_FINISHED_WIRE_LEN) {
            /* All summary records drained: emit Sniffer Finished Marker */
            emit_finished_and_idle();
        }
    }
}

uint16_t can_sniffer_get_dropped_count(void) {
    return s_dropped_events;
}

uint8_t can_sniffer_get_unique_id_count(void) {
    return s_num_ids;
}

#else /* !CANBOX_ENABLE_SNIFFER */

void can_sniffer_init(void) {}
void can_sniffer_start(uint8_t mode, uint8_t duration_s, uint32_t now_ms) {
    (void)mode; (void)duration_s; (void)now_ms;
}
void can_sniffer_stop(uint32_t now_ms) { (void)now_ms; }
void can_sniffer_abort(uint32_t now_ms) { (void)now_ms; }
bool can_sniffer_is_active(void) { return false; }
void can_sniffer_on_can_frame(const can_frame_t *frame, bool is_tx, uint32_t now_ms) {
    (void)frame; (void)is_tx; (void)now_ms;
}
void can_sniffer_poll_10ms(uint32_t now_ms) { (void)now_ms; }
uint16_t can_sniffer_get_dropped_count(void) { return 0; }
uint8_t can_sniffer_get_unique_id_count(void) { return 0; }
void can_sniffer_set_min_delta_interval_ms(uint16_t interval_ms) { (void)interval_ms; }

#endif /* CANBOX_ENABLE_SNIFFER */
