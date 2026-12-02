#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#include "hal/hal_can.h"
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <stdlib.h>

#define CAN_INTERFACE_NAME "vcan0"

static int  s_can_fd = -1;
static bool s_can_silent = false;

void hal_can_set_silent(bool silent) {
    s_can_silent = silent;
}

bool hal_can_is_silent(void) {
    return s_can_silent;
}

hal_status_t hal_can_init(can_baudrate_t baudrate) {
    (void)baudrate; // Baudrate is determined by the virtual link setup on Linux host
    s_can_silent = true;

    if (s_can_fd >= 0) {
        close(s_can_fd);
        s_can_fd = -1;
    }

    const char *iface = getenv("CANBOX_CAN_IFACE");
    if (!iface || iface[0] == '\0') {
        iface = CAN_INTERFACE_NAME;
    }

    s_can_fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (s_can_fd < 0) {
        perror("[CAN] Socket creation failed");
        return HAL_STATUS_ERROR;
    }

    struct ifreq ifr;
    strncpy(ifr.ifr_name, iface, IFNAMSIZ - 1);
    ifr.ifr_name[IFNAMSIZ - 1] = '\0';

    if (ioctl(s_can_fd, SIOCGIFINDEX, &ifr) < 0) {
        fprintf(stderr, "[CAN] Interface %s not found. Run:\n"
                        "  sudo ip link add dev %s type vcan\n"
                        "  sudo ip link set up %s\n",
                iface, iface, iface);
        close(s_can_fd);
        s_can_fd = -1;
        return HAL_STATUS_ERROR;
    }

    struct sockaddr_can addr;
    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(s_can_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("[CAN] Socket bind failed");
        close(s_can_fd);
        s_can_fd = -1;
        return HAL_STATUS_ERROR;
    }

    // Set non-blocking operation
    int flags = fcntl(s_can_fd, F_GETFL, 0);
    if (flags < 0 || fcntl(s_can_fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        perror("[CAN] Setting non-blocking mode failed");
        close(s_can_fd);
        s_can_fd = -1;
        return HAL_STATUS_ERROR;
    }

    return HAL_STATUS_OK;
}

hal_status_t hal_can_set_filters(const can_filter_t *filters, uint8_t count) {
    if (s_can_fd < 0 || count == 0 || !filters) {
        return HAL_STATUS_ERROR;
    }

    struct can_filter rfilter[count];
    for (uint8_t i = 0; i < count; i++) {
        rfilter[i].can_id = filters[i].id;
        if (filters[i].is_extended) {
            rfilter[i].can_id |= CAN_EFF_FLAG;
            rfilter[i].can_mask = (filters[i].mask & CAN_EFF_MASK) | CAN_EFF_FLAG;
        } else {
            rfilter[i].can_mask = (filters[i].mask & CAN_SFF_MASK);
        }
    }

    if (setsockopt(s_can_fd, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter)) < 0) {
        perror("[CAN] Failed to apply filters");
        return HAL_STATUS_ERROR;
    }

    return HAL_STATUS_OK;
}

static can_frame_t s_native_last_sent_frame;
static bool        s_native_has_sent_frame = false;

#define HAL_CAN_NATIVE_MAX_HISTORY 16
static can_frame_t s_native_sent_history[HAL_CAN_NATIVE_MAX_HISTORY];
static size_t      s_native_sent_history_count = 0;
static hal_can_tx_hook_t s_can_tx_hook = NULL;

void hal_can_set_tx_hook(hal_can_tx_hook_t hook) {
    s_can_tx_hook = hook;
}

bool hal_can_native_get_last_sent_frame(can_frame_t *out_frame) {
    if (!s_native_has_sent_frame || !out_frame) return false;
    *out_frame = s_native_last_sent_frame;
    return true;
}

size_t hal_can_native_get_sent_history(can_frame_t *out_frames, size_t max_count) {
    if (!out_frames || max_count == 0) return 0;
    size_t count = (s_native_sent_history_count < max_count) ? s_native_sent_history_count : max_count;
    memcpy(out_frames, s_native_sent_history, count * sizeof(can_frame_t));
    return count;
}

void hal_can_native_clear_sent_frame(void) {
    s_native_has_sent_frame = false;
    s_native_sent_history_count = 0;
    memset(&s_native_last_sent_frame, 0, sizeof(s_native_last_sent_frame));
}

hal_status_t hal_can_send(const can_frame_t *frame) {
    if (!frame) {
        return HAL_STATUS_ERROR;
    }
    if (s_can_silent) {
        return HAL_STATUS_BUSY;
    }

    if (s_can_tx_hook) {
        s_can_tx_hook(frame);
    }

    s_native_last_sent_frame = *frame;
    s_native_has_sent_frame = true;
    if (s_native_sent_history_count < HAL_CAN_NATIVE_MAX_HISTORY) {
        s_native_sent_history[s_native_sent_history_count++] = *frame;
    }

    if (s_can_fd < 0) {
        return HAL_STATUS_OK;
    }

    struct can_frame linux_frame;
    memset(&linux_frame, 0, sizeof(linux_frame));

    linux_frame.can_id = frame->id;
    if (frame->is_extended) {
        linux_frame.can_id |= CAN_EFF_FLAG;
    }
    if (frame->is_remote) {
        linux_frame.can_id |= CAN_RTR_FLAG;
    }

    linux_frame.can_dlc = (frame->dlc > CAN_MAX_DLC) ? CAN_MAX_DLC : frame->dlc;
    memcpy(linux_frame.data, frame->data, linux_frame.can_dlc);

    ssize_t bytes_written = write(s_can_fd, &linux_frame, sizeof(linux_frame));
    if (bytes_written != sizeof(linux_frame)) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return HAL_STATUS_BUSY;
        }
        return HAL_STATUS_ERROR;
    }

    return HAL_STATUS_OK;
}

hal_status_t hal_can_receive(can_frame_t *frame) {
    if (s_can_fd < 0 || !frame) {
        return HAL_STATUS_ERROR;
    }

    struct can_frame linux_frame;
    ssize_t bytes_read = read(s_can_fd, &linux_frame, sizeof(linux_frame));

    if (bytes_read < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return HAL_STATUS_TIMEOUT; // Queue empty
        }
        return HAL_STATUS_ERROR;
    }

    if ((size_t)bytes_read < sizeof(linux_frame)) {
        return HAL_STATUS_ERROR;
    }

    frame->is_extended = (linux_frame.can_id & CAN_EFF_FLAG) != 0;
    frame->is_remote   = (linux_frame.can_id & CAN_RTR_FLAG) != 0;
    frame->id          = frame->is_extended ? (linux_frame.can_id & CAN_EFF_MASK)
                                            : (linux_frame.can_id & CAN_SFF_MASK);
    frame->dlc         = linux_frame.can_dlc;
    memcpy(frame->data, linux_frame.data, linux_frame.can_dlc);
    frame->timestamp_ms = hal_get_tick_ms();

    return HAL_STATUS_OK;
}
