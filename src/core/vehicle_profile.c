#include "core/vehicle_profile.h"
#include "core/canbox_config.h"
#include <stddef.h>

#if (CANBOX_PROFILE) == CANBOX_PROFILE_PSA_407

extern const vehicle_profile_t g_profile_psa;

void vehicle_profile_init(void) {
    if (g_profile_psa.init) {
        g_profile_psa.init();
    }
}

bool vehicle_profile_set_active(vehicle_profile_id_t profile_id) {
    if (profile_id == VEHICLE_PROFILE_PSA_2004) {
        can_router_rebuild_filter();
        return true;
    }
    return false;
}

const vehicle_profile_t *vehicle_profile_get_active(void) {
    return &g_profile_psa;
}

void vehicle_profile_process_frame(const can_frame_t *frame, vehicle_state_t *state) {
    if (!frame || !state) {
        return;
    }

    for (uint8_t i = 0; i < g_profile_psa.rule_count; i++) {
        if (g_profile_psa.rules[i].can_id == frame->id) {
            if (g_profile_psa.rules[i].handler) {
                g_profile_psa.rules[i].handler(frame, state);
            }
            break;
        }
    }
}

bool vehicle_profile_reset_trip(uint8_t trip_index) {
    if (g_profile_psa.reset_trip) {
        return g_profile_psa.reset_trip(trip_index);
    }
    return false;
}

bool vehicle_profile_query_alerts(void) {
    if (g_profile_psa.query_alerts) {
        return g_profile_psa.query_alerts();
    }
    return false;
}

bool vehicle_profile_set_car_config(uint8_t cmd_id, uint8_t setting_id, uint8_t value, vehicle_config_t *cfg) {
    if (g_profile_psa.set_car_config) {
        return g_profile_psa.set_car_config(cmd_id, setting_id, value, cfg);
    }
    return false;
}

#else

#if CANBOX_HAS_PROFILE_PSA
extern const vehicle_profile_t g_profile_psa;
#endif
#if CANBOX_HAS_PROFILE_VAG
extern const vehicle_profile_t g_profile_vag;
#endif

static const vehicle_profile_t *s_available_profiles[] = {
#if CANBOX_HAS_PROFILE_PSA
    [VEHICLE_PROFILE_PSA_2004]    = &g_profile_psa,
#else
    [VEHICLE_PROFILE_PSA_2004]    = NULL,
#endif
#if CANBOX_HAS_PROFILE_VAG
    [VEHICLE_PROFILE_VAG_PQ35]    = &g_profile_vag,
#else
    [VEHICLE_PROFILE_VAG_PQ35]    = NULL,
#endif
    [VEHICLE_PROFILE_RENAULT]     = NULL,
    [VEHICLE_PROFILE_TOYOTA_TNGA] = NULL,
};

#if defined(PLATFORM_LINUX)
#include <stdlib.h>
#include <strings.h>
#endif

#if CANBOX_HAS_PROFILE_PSA
static const vehicle_profile_t *s_active_profile = &g_profile_psa;
#elif CANBOX_HAS_PROFILE_VAG
static const vehicle_profile_t *s_active_profile = &g_profile_vag;
#else
static const vehicle_profile_t *s_active_profile = NULL;
#endif

void vehicle_profile_init(void) {
#if defined(PLATFORM_LINUX)
    const char *prof_env = getenv("CANBOX_VEHICLE_PROFILE");
    if (prof_env && prof_env[0] != '\0') {
        if (strcasecmp(prof_env, "psa") == 0 || strcasecmp(prof_env, "psa_2004") == 0 || strcasecmp(prof_env, "peugeot_407") == 0) {
            vehicle_profile_set_active(VEHICLE_PROFILE_PSA_2004);
        } else if (strcasecmp(prof_env, "vag") == 0 || strcasecmp(prof_env, "vag_pq35") == 0) {
            vehicle_profile_set_active(VEHICLE_PROFILE_VAG_PQ35);
        }
    }
#endif
    if (s_active_profile && s_active_profile->init) {
        s_active_profile->init();
    }
}

bool vehicle_profile_set_active(vehicle_profile_id_t profile_id) {
    if (profile_id >= VEHICLE_PROFILE_COUNT) {
        return false;
    }
    if (s_available_profiles[profile_id] == NULL) {
        return false;
    }
    if (s_active_profile == s_available_profiles[profile_id]) {
        /* Already active: preserve live cached state (BSI Profile 1, 0x0F6, RD4, TPMS) */
        can_router_rebuild_filter();
        return true;
    }
    s_active_profile = s_available_profiles[profile_id];
    if (s_active_profile->init) {
        s_active_profile->init();
    }
    can_router_rebuild_filter();
    return true;
}

const vehicle_profile_t *vehicle_profile_get_active(void) {
    return s_active_profile;
}

void vehicle_profile_process_frame(const can_frame_t *frame, vehicle_state_t *state) {
    if (!s_active_profile || !frame || !state) {
        return;
    }

    for (uint8_t i = 0; i < s_active_profile->rule_count; i++) {
        if (s_active_profile->rules[i].can_id == frame->id) {
            if (s_active_profile->rules[i].handler) {
                s_active_profile->rules[i].handler(frame, state);
            }
            break;
        }
    }
}

bool vehicle_profile_reset_trip(uint8_t trip_index) {
    if (s_active_profile && s_active_profile->reset_trip) {
        return s_active_profile->reset_trip(trip_index);
    }
    return false;
}

bool vehicle_profile_query_alerts(void) {
    if (s_active_profile && s_active_profile->query_alerts) {
        return s_active_profile->query_alerts();
    }
    return false;
}

bool vehicle_profile_set_car_config(uint8_t cmd_id, uint8_t setting_id, uint8_t value, vehicle_config_t *cfg) {
    if (s_active_profile && s_active_profile->set_car_config) {
        return s_active_profile->set_car_config(cmd_id, setting_id, value, cfg);
    }
    return false;
}

#endif
