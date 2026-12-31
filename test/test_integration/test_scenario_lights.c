#include "unity.h"
#include "can_log_player.h"
#include "core/can_router.h"
#include "hal/hal_gpio.h"
#include "protocols/hiworld_psa_builders.h"

static const char *LOG_PATH = "test/test_integration/data/lights_off_side_light_on_headlights_on.csv";

void test_scenario_lights_off_side_light_on_headlights_on(void) {
    can_log_player_t player;
    bool opened = can_log_player_open(&player, LOG_PATH);
    TEST_ASSERT_TRUE_MESSAGE(opened, "Failed to open CAN log CSV file");

    can_router_init();

    // -------------------------------------------------------------------------
    // Scenario Step 1: Initial Baseline & Lights OFF State (lights_off)
    // Replay initial frames before side lights are switched ON (t < 10.35s).
    // First 0x128 frame arrives at Frame 42 (t = 8.060354s) with D5 = 0x00.
    // -------------------------------------------------------------------------
    uint32_t count = can_log_player_replay_until_timestamp(&player, 10000000ULL); // 10.0s mark
    TEST_ASSERT_EQUAL_UINT32(604, count);
    TEST_ASSERT_EQUAL_UINT32(604, player.frames_processed);

    const vehicle_state_t *state = can_router_get_state();

    // Verify lights_off: all lighting indicators remain false (OFF)
    TEST_ASSERT_FALSE_MESSAGE(state->lights.side_light, "Expected side_light OFF in lights_off phase");
    TEST_ASSERT_FALSE_MESSAGE(state->lights.headlights, "Expected headlights OFF in lights_off phase");
    TEST_ASSERT_FALSE_MESSAGE(state->lights.high_beam,  "Expected high_beam OFF in lights_off phase");
    TEST_ASSERT_FALSE_MESSAGE(state->lights.front_fog,  "Expected front_fog OFF in lights_off phase");
    TEST_ASSERT_FALSE_MESSAGE(state->lights.rear_fog,   "Expected rear_fog OFF in lights_off phase");
    TEST_ASSERT_FALSE_MESSAGE(state->lights.illumination, "Expected illumination OFF in lights_off phase");
    TEST_ASSERT_EQUAL_UINT8(15, state->lights.brightness);
    TEST_ASSERT_FALSE_MESSAGE(hal_gpio_read(GPIO_PIN_ILL_OUT), "Expected GPIO_PIN_ILL_OUT LOW in lights_off phase");

    // Ignition and periodic virtual time assertions
    TEST_ASSERT_EQUAL_UINT8(VEHICLE_IGNITION_ON, state->ignition_state);
    TEST_ASSERT_EQUAL_UINT32(20, player.periodic_ticks_fired);

    // -------------------------------------------------------------------------
    // Scenario Step 2: Side Lights Activation (side_light_on)
    // Replay through frame 711 (t = 10.354113s) where 0x128 D5 changes to 0x80.
    // -------------------------------------------------------------------------
    count = can_log_player_replay_until_timestamp(&player, 10354113ULL);
    TEST_ASSERT_GREATER_THAN(0, count);
    TEST_ASSERT_EQUAL_UINT32(711, player.frames_processed);

    // Verify side_light_on: side_light is ON, headlights remain OFF.
    // At frame 711 (10.354s), 0x036 still has B3=0x0F (dash night illumination OFF),
    // so GPIO_PIN_ILL_OUT must remain LOW until 0x036 asserts B3[5] (0x20).
    TEST_ASSERT_TRUE_MESSAGE(state->lights.side_light,  "Expected side_light ON in side_light_on phase");
    TEST_ASSERT_FALSE_MESSAGE(state->lights.headlights, "Expected headlights OFF in side_light_on phase");
    TEST_ASSERT_FALSE_MESSAGE(state->lights.high_beam,  "Expected high_beam OFF in side_light_on phase");
    TEST_ASSERT_FALSE_MESSAGE(state->lights.illumination, "Expected illumination OFF before 0x036 B3[5] asserts");
    TEST_ASSERT_FALSE_MESSAGE(hal_gpio_read(GPIO_PIN_ILL_OUT), "Expected GPIO_PIN_ILL_OUT LOW before 0x036 B3[5] asserts");

    // Advance 51 ms to frame 727 (t = 10.405314s) where 0x036 B3 transitions to 0x2A.
    count = can_log_player_replay_until_timestamp(&player, 10405314ULL);
    TEST_ASSERT_GREATER_THAN(0, count);
    TEST_ASSERT_TRUE_MESSAGE(state->lights.illumination, "Expected illumination ON once 0x036 B3=0x2A arrives");
    TEST_ASSERT_TRUE_MESSAGE(hal_gpio_read(GPIO_PIN_ILL_OUT), "Expected GPIO_PIN_ILL_OUT HIGH once 0x036 B3=0x2A arrives");

    // -------------------------------------------------------------------------
    // Scenario Step 3: Dipped Headlights Activation (headlights_on)
    // Replay through frame 1323 (t = 12.455485s) where 0x128 D5 changes to 0xC0
    // (0x80 side lights | 0x40 headlights).
    // -------------------------------------------------------------------------
    count = can_log_player_replay_until_timestamp(&player, 12455485ULL);
    TEST_ASSERT_GREATER_THAN(0, count);
    TEST_ASSERT_EQUAL_UINT32(1323, player.frames_processed);

    // Verify headlights_on: both side_light and headlights are ON
    TEST_ASSERT_TRUE_MESSAGE(state->lights.side_light,  "Expected side_light ON in headlights_on phase");
    TEST_ASSERT_TRUE_MESSAGE(state->lights.headlights,  "Expected headlights ON in headlights_on phase");
    TEST_ASSERT_FALSE_MESSAGE(state->lights.high_beam,  "Expected high_beam OFF in headlights_on phase");
    TEST_ASSERT_TRUE_MESSAGE(state->lights.illumination, "Expected illumination ON in headlights_on phase");
    TEST_ASSERT_EQUAL_UINT8(10, state->lights.brightness);
    TEST_ASSERT_TRUE_MESSAGE(hal_gpio_read(GPIO_PIN_ILL_OUT), "Expected GPIO_PIN_ILL_OUT HIGH in headlights_on phase");

    // -------------------------------------------------------------------------
    // Scenario Step 4: High Beam Transition & Full Scenario Completion
    // Replay remaining frames through end of log (t = 18.223402s).
    // -------------------------------------------------------------------------
    can_log_player_replay_all(&player);

    TEST_ASSERT_EQUAL_UINT32(2992, player.frames_processed);
    TEST_ASSERT_EQUAL_UINT32(103, player.periodic_ticks_fired);
    TEST_ASSERT_EQUAL_UINT64(10300920ULL, player.simulated_elapsed_us);

    // Final settled lighting state check (in frame 1945 D5=0xA0: side_light + high_beam)
    TEST_ASSERT_TRUE(state->lights.side_light);
    TEST_ASSERT_TRUE(state->lights.high_beam);
    TEST_ASSERT_TRUE(hal_gpio_read(GPIO_PIN_ILL_OUT));

    can_log_player_close(&player);
}

void test_scenario_lights_drl_daylight_does_not_assert_ill(void) {
    can_router_init();
    const vehicle_state_t *state = can_router_get_state();

    /* Daytime with DRL ON: 0x036 B3=0x0F (B3[5]=0, rheostat 15) + 0x128 B4=0x40 (headlights=1) */
    can_frame_t frame_036 = {
        .id = 0x036, .dlc = 8,
        .data = {0x0E, 0x00, 0x00, 0x0F, 0x21, 0x00, 0x00, 0xA0}
    };
    can_frame_t frame_128 = {
        .id = 0x128, .dlc = 8,
        .data = {0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00}
    };

    can_router_process_can(&frame_036);
    can_router_process_can(&frame_128);
    TEST_ASSERT_TRUE_MESSAGE(state->lights.headlights, "Expected 0x128 B4=0x40 to set headlights");
    TEST_ASSERT_FALSE_MESSAGE(state->lights.illumination, "Expected 0x036 B3=0x0F to keep illumination OFF");
    TEST_ASSERT_FALSE_MESSAGE(hal_gpio_read(GPIO_PIN_ILL_OUT), "DRL headlights in daylight must NOT assert GPIO_PIN_ILL_OUT");

    /* Even with side_light + headlights both set on 0x128, daytime 0x036 B3=0x0F keeps ILL=0 */
    frame_128.data[4] = 0xC0;
    can_router_process_can(&frame_128);
    TEST_ASSERT_TRUE(state->lights.side_light);
    TEST_ASSERT_FALSE_MESSAGE(hal_gpio_read(GPIO_PIN_ILL_OUT), "0x128 side_light/headlights must NOT override 0x036 B3[5]=0");

    /* Night / low beam dash illumination: 0x036 B3=0x2A -> ILL=1 */
    frame_036.data[3] = 0x2A;
    can_router_process_can(&frame_036);
    TEST_ASSERT_TRUE(state->lights.illumination);
    TEST_ASSERT_TRUE_MESSAGE(hal_gpio_read(GPIO_PIN_ILL_OUT), "0x036 B3=0x2A must assert GPIO_PIN_ILL_OUT");

    /* Back to daytime: 0x036 B3=0x0F -> ILL=0 */
    frame_036.data[3] = 0x0F;
    can_router_process_can(&frame_036);
    TEST_ASSERT_FALSE(state->lights.illumination);
    TEST_ASSERT_FALSE_MESSAGE(hal_gpio_read(GPIO_PIN_ILL_OUT), "0x036 B3=0x0F must deassert GPIO_PIN_ILL_OUT");

    /* Night max brightness: 0x036 B3=0x2F -> ILL=1 */
    frame_036.data[3] = 0x2F;
    can_router_process_can(&frame_036);
    TEST_ASSERT_TRUE(state->lights.illumination);
    TEST_ASSERT_TRUE_MESSAGE(hal_gpio_read(GPIO_PIN_ILL_OUT), "0x036 B3=0x2F must assert GPIO_PIN_ILL_OUT");
}

void test_scenario_handbrake_0x128_authority(void) {
    can_router_init();
    const vehicle_state_t *state = can_router_get_state();

    /* Real-car 0x036 (B1=0x00) and synthetic 0x036 (B1=0x01) must NOT touch state->handbrake */
    can_frame_t frame_036 = {
        .id = 0x036, .dlc = 8,
        .data = {0x0E, 0x01, 0x00, 0x0F, 0x21, 0x00, 0x00, 0xA0}
    };
    can_router_process_can(&frame_036);
    TEST_ASSERT_FALSE_MESSAGE(state->handbrake, "0x036 B1[0] must not set handbrake on Peugeot 407");

    /* Real-car 0x220 (00 80) and 00 81 must NOT touch state->handbrake */
    can_frame_t frame_220 = {
        .id = 0x220, .dlc = 2,
        .data = {0x00, 0x81}
    };
    can_router_process_can(&frame_220);
    TEST_ASSERT_FALSE_MESSAGE(state->handbrake, "0x220 must not set handbrake");

    /* Pull handbrake: 0x128 B0[5] (0x20) = 1 */
    can_frame_t frame_128 = {
        .id = 0x128, .dlc = 8,
        .data = {0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}
    };
    can_router_process_can(&frame_128);
    TEST_ASSERT_TRUE_MESSAGE(state->handbrake, "0x128 B0=0x20 must assert handbrake");

    /* Subsequent real-car 0x036 with B1=0x00 must NOT clear handbrake */
    frame_036.data[1] = 0x00;
    can_router_process_can(&frame_036);
    TEST_ASSERT_TRUE_MESSAGE(state->handbrake, "0x036 B1=0x00 must not overwrite 0x128 handbrake");

    /* Verify Cmd 0xEB Byte 0 Bit 3 (0x08) and Cmd 0x1A Byte 1 Bit 3 (0x08) reflect handbrake=true */
    uint8_t out_buf[24];
    size_t len = build_hiworld_telemetry_eb(state, out_buf, sizeof(out_buf));
    TEST_ASSERT_EQUAL_UINT32(21, len);
    TEST_ASSERT_TRUE((out_buf[4] & 0x08U) != 0U);

    len = build_hiworld_telemetry_1a(state, out_buf, sizeof(out_buf));
    TEST_ASSERT_EQUAL_UINT32(17, len);
    TEST_ASSERT_TRUE((out_buf[5] & 0x08U) != 0U);

    /* Release handbrake: 0x128 B0[5] (0x20) = 0 */
    frame_128.data[0] = 0x00;
    can_router_process_can(&frame_128);
    TEST_ASSERT_FALSE_MESSAGE(state->handbrake, "0x128 B0=0x00 must clear handbrake");

    len = build_hiworld_telemetry_eb(state, out_buf, sizeof(out_buf));
    TEST_ASSERT_EQUAL_UINT32(21, len);
    TEST_ASSERT_TRUE((out_buf[4] & 0x08U) == 0U);
}

void test_scenario_fuel_low_warning_0x128_authority(void) {
    can_router_init();
    const vehicle_state_t *state = can_router_get_state();

    /* 1. Low-fuel popup on 0x1A1 (0x00E0) must NOT latch state->fuel_low_warning */
    can_frame_t frame_1a1 = {
        .id = 0x1A1, .dlc = 8,
        .data = {0x80, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}
    };
    can_router_process_can(&frame_1a1);
    TEST_ASSERT_FALSE_MESSAGE(state->fuel_low_warning, "0x1A1 0x00E0 must not latch fuel_low_warning");

    /* 2. Cluster low-fuel lamp ON: 0x128 B0[4] (0x10) = 1 */
    can_frame_t frame_128 = {
        .id = 0x128, .dlc = 8,
        .data = {0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}
    };
    can_router_process_can(&frame_128);
    TEST_ASSERT_TRUE_MESSAGE(state->fuel_low_warning, "0x128 B0=0x10 must assert fuel_low_warning");

    /* Verify Cmd 0xEB Byte 0 Bit 4 (0x10) and Cmd 0x1A Byte 1 Bit 4 (0x10) reflect fuel_low_warning=true */
    uint8_t out_buf[24];
    size_t len = build_hiworld_telemetry_eb(state, out_buf, sizeof(out_buf));
    TEST_ASSERT_EQUAL_UINT32(21, len);
    TEST_ASSERT_TRUE((out_buf[4] & 0x10U) != 0U);

    len = build_hiworld_telemetry_1a(state, out_buf, sizeof(out_buf));
    TEST_ASSERT_EQUAL_UINT32(17, len);
    TEST_ASSERT_TRUE((out_buf[5] & 0x10U) != 0U);

    /* 3. Cluster low-fuel lamp OFF after refueling: 0x128 B0[4] (0x10) = 0 */
    frame_128.data[0] = 0x00;
    can_router_process_can(&frame_128);
    TEST_ASSERT_FALSE_MESSAGE(state->fuel_low_warning, "0x128 B0=0x00 must clear fuel_low_warning");

    len = build_hiworld_telemetry_eb(state, out_buf, sizeof(out_buf));
    TEST_ASSERT_EQUAL_UINT32(21, len);
    TEST_ASSERT_TRUE((out_buf[4] & 0x10U) == 0U);

    len = build_hiworld_telemetry_1a(state, out_buf, sizeof(out_buf));
    TEST_ASSERT_EQUAL_UINT32(17, len);
    TEST_ASSERT_TRUE((out_buf[5] & 0x10U) == 0U);
}
