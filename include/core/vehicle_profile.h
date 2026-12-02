#ifndef VEHICLE_PROFILE_H
#define VEHICLE_PROFILE_H

#include <stdint.h>
#include <stdbool.h>
#include "hal/hal_can.h"
#include "core/can_router.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    VEHICLE_PROFILE_PSA_2004 = 0,
    VEHICLE_PROFILE_VAG_PQ35,
    VEHICLE_PROFILE_RENAULT,
    VEHICLE_PROFILE_TOYOTA_TNGA,
    VEHICLE_PROFILE_COUNT
} vehicle_profile_id_t;

typedef void (*profile_can_decoder_t)(const can_frame_t *frame, vehicle_state_t *state);

typedef struct {
    uint32_t              can_id;
    profile_can_decoder_t handler;
} profile_can_rule_t;

typedef struct {
    vehicle_profile_id_t       id;
    const char                *name;
    can_baudrate_t             default_baud;
    const profile_can_rule_t  *rules;
    uint8_t                    rule_count;
    void                     (*init)(void);
    void                     (*on_bus_sleep)(void);
    bool                     (*reset_trip)(uint8_t trip_index);
    bool                     (*query_alerts)(void);
    bool                     (*set_car_config)(uint8_t cmd_id, uint8_t setting_id, uint8_t value, vehicle_config_t *cfg);
} vehicle_profile_t;

void vehicle_profile_init(void);
bool vehicle_profile_set_active(vehicle_profile_id_t profile_id);
const vehicle_profile_t *vehicle_profile_get_active(void);
void vehicle_profile_process_frame(const can_frame_t *frame, vehicle_state_t *state);
bool vehicle_profile_reset_trip(uint8_t trip_index);
bool vehicle_profile_query_alerts(void);
bool vehicle_profile_set_car_config(uint8_t cmd_id, uint8_t setting_id, uint8_t value, vehicle_config_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* VEHICLE_PROFILE_H */
