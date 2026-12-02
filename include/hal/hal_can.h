#ifndef HAL_CAN_H
#define HAL_CAN_H

#include <stdint.h>
#include <stdbool.h>
#include "hal_system.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_MAX_DLC 8

typedef enum {
    CAN_BAUD_125K = 125000,
    CAN_BAUD_250K = 250000,
    CAN_BAUD_500K = 500000,
    CAN_BAUD_1M   = 1000000
} can_baudrate_t;

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[CAN_MAX_DLC];
    bool     is_extended;
    bool     is_remote;
    uint32_t timestamp_ms;
} can_frame_t;

typedef struct {
    uint32_t id;
    uint32_t mask;
    bool     is_extended;
} can_filter_t;

typedef void (*hal_can_tx_hook_t)(const can_frame_t *frame);

/**
 * @brief Register a hook called whenever a frame is sent via hal_can_send().
 */
void hal_can_set_tx_hook(hal_can_tx_hook_t hook);

/**
 * @brief Initialize the CAN controller and physical transceiver.
 */
hal_status_t hal_can_init(can_baudrate_t baudrate);

/**
 * @brief Enable or disable CAN controller hardware Silent (Listen-Only) mode.
 * When silent == true, the controller receives frames without driving ACK/error bits
 * and hal_can_send() returns HAL_STATUS_BUSY without queuing TX objects.
 */
void hal_can_set_silent(bool silent);

/**
 * @brief Return true if the CAN controller is currently in Silent Mode.
 */
bool hal_can_is_silent(void);

/**
 * @brief Configure hardware accept filters.
 * @param filters Array of filter definitions.
 * @param count Number of filters in the array.
 */
hal_status_t hal_can_set_filters(const can_filter_t *filters, uint8_t count);

/**
 * @brief Push a CAN frame to the hardware TX mailbox/buffer.
 * @return HAL_STATUS_OK on enqueue, HAL_STATUS_BUSY or HAL_STATUS_OVERFLOW if mailbox/ringbuffer is full.
 */
hal_status_t hal_can_send(const can_frame_t *frame);

/**
 * @brief Retrieves the next frame from the reception ring buffer (non-blocking).
 * @return HAL_STATUS_OK if frame retrieved, HAL_STATUS_TIMEOUT/HAL_STATUS_ERROR if no frames waiting.
 */
hal_status_t hal_can_receive(can_frame_t *frame);

#ifdef __cplusplus
}
#endif

#endif /* HAL_CAN_H */
