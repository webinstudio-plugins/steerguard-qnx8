#include "steerguard_core.h"
#include <stdio.h>
#include <stdlib.h>

#ifdef SG_HEAP_WRAP
static volatile int g_heap_calls = 0;
static volatile int g_trap_armed = 0;

void *__real_malloc(size_t sz);
void *__real_calloc(size_t n, size_t sz);
void *__real_realloc(void *p, size_t sz);
void  __real_free(void *p);

void *__wrap_malloc(size_t sz) {
    if (g_trap_armed) g_heap_calls++;
    return __real_malloc(sz);
}
void *__wrap_calloc(size_t n, size_t sz) {
    if (g_trap_armed) g_heap_calls++;
    return __real_calloc(n, sz);
}
void *__wrap_realloc(void *p, size_t sz) {
    if (g_trap_armed) g_heap_calls++;
    return __real_realloc(p, sz);
}
void __wrap_free(void *p) {
    if (g_trap_armed) g_heap_calls++;
    __real_free(p);
}
#endif

static int g_pass = 0;
static int g_fail = 0;

#define ASSERT_EQ(actual, expected, name) do { \
    long long _a = (long long)(actual); \
    long long _e = (long long)(expected); \
    if (_a == _e) { g_pass++; } \
    else { g_fail++; fprintf(stderr, "FAIL [%s]: got %lld, expected %lld\n", (name), _a, _e); } \
} while (0)

#define ASSERT_TRUE(cond, name) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; fprintf(stderr, "FAIL [%s]\n", (name)); } \
} while (0)

static sg_frame_t make_frame(uint8_t alive, uint16_t speed, int32_t cmd, int32_t a, int32_t b, int32_t yaw, int16_t torque) {
    sg_frame_t f;
    f.alive_counter = alive;
    f.ch_a_hw_ok = 1u;
    f.ch_b_hw_ok = 1u;
    f.speed_dkmh = speed;
    f.torque_mnm = torque;
    f.cmd_angle_mdeg = cmd;
    f.ch_a_angle_mdeg = a;
    f.ch_b_angle_mdeg = b;
    f.yaw_rate_mdeg_s = yaw;
    f.crc8 = sg_compute_e2e_crc8(&f);
    return f;
}

int main(void) {
    sg_state_t st;
    sg_output_t out;

#ifdef SG_HEAP_WRAP
    g_heap_calls = 0;
    g_trap_armed = 1;
#endif

    /* T1: Speed-dependent rollover-safe envelope exact points */
    ASSERT_EQ(sg_max_angle_mdeg(0u),    540000, "T1_envelope_0kmh");
    ASSERT_EQ(sg_max_angle_mdeg(150u),  540000, "T1_envelope_15kmh");
    ASSERT_EQ(sg_max_angle_mdeg(600u),  180000, "T1_envelope_60kmh");
    ASSERT_EQ(sg_max_angle_mdeg(1300u), 42000,  "T1_envelope_130kmh");
    ASSERT_EQ(sg_max_angle_mdeg(2000u), 42000,  "T1_envelope_200kmh");

    /* T2: Nominal steering tracking with slew rate limit */
    sg_init(&st);
    sg_frame_t f = make_frame(0u, 800u, 1000, 300, 320, 150, 1200);
    sg_step(&st, &f, &out);
    ASSERT_EQ(out.mode, SG_MODE_NORMAL, "T2_nominal_mode");
    ASSERT_EQ(out.fused_angle_mdeg, 310, "T2_nominal_fused");
    ASSERT_EQ(out.actuated_angle_mdeg, 450, "T2_slew_clamped_step1");
    ASSERT_TRUE((out.fault_mask & SG_FAULT_SLEW_CLAMPED) != 0u, "T2_slew_flag");

    /* T3: Highway rollover envelope clamp (130 km/h -> max +/-42 deg) */
    sg_init(&st);
    st.actuated_angle_mdeg = 41900;
    f = make_frame(1u, 1300u, 90000, 41900, 41900, 26000, 3500);
    sg_step(&st, &f, &out);
    ASSERT_EQ(out.actuated_angle_mdeg, 42000, "T3_highway_clamp_42deg");
    ASSERT_TRUE((out.fault_mask & SG_FAULT_ENVELOPE_CLAMPED) != 0u, "T3_envelope_flag");

    /* T4: Single AUTOSAR E2E CRC-8 bit-flip enters DEGRADED_E2E_HOLD, 3 consecutive trips LIMP_HOME */
    sg_init(&st);
    f = make_frame(0u, 600u, 300, 300, 300, 110, 800);
    sg_step(&st, &f, &out);
    ASSERT_EQ(out.mode, SG_MODE_NORMAL, "T4_pre_crc_normal");
    f = make_frame(1u, 600u, 400, 400, 400, 150, 800);
    f.crc8 ^= 0x01u; /* single bit flip */
    sg_step(&st, &f, &out);
    ASSERT_EQ(out.mode, SG_MODE_DEGRADED_E2E_HOLD, "T4_single_crc_hold");
    ASSERT_EQ(out.actuated_angle_mdeg, 300, "T4_hold_prev_angle");
    ASSERT_TRUE((out.fault_mask & SG_FAULT_E2E_CRC) != 0u, "T4_crc_flag");
    sg_step(&st, &f, &out);
    sg_step(&st, &f, &out);
    ASSERT_EQ(out.mode, SG_MODE_LIMP_HOME_CENTERING, "T4_triple_crc_limp_home");
    ASSERT_EQ(out.actuated_angle_mdeg, 150, "T4_limp_home_ramp_toward_zero");

    /* T5: Frozen AUTOSAR E2E alive counter rejected immediately */
    sg_init(&st);
    f = make_frame(5u, 500u, 200, 200, 200, 60, 500);
    sg_step(&st, &f, &out);
    f = make_frame(5u, 500u, 300, 300, 300, 90, 500); /* repeated alive counter 5 */
    sg_step(&st, &f, &out);
    ASSERT_EQ(out.e2e_valid, 0u, "T5_frozen_alive_rejected");
    ASSERT_TRUE((out.fault_mask & SG_FAULT_E2E_ALIVE) != 0u, "T5_alive_flag");

    /* T6: CH-A stuck/divergence isolated via CH-C kinematic yaw cross-check -> DEGRADED_CH_B */
    sg_init(&st);
    for (uint8_t k = 0u; k < 4u; ++k) {
        /* At 100 km/h (1000 dkmh), yaw = +10000 mdeg/s -> kinematic ref = +16000 mdeg.
           CH-B reports +16000 (matches kinematics), CH-A stuck at -20000 -> isolate CH-A! */
        f = make_frame(k, 1000u, 16000, -20000, 16000, 10000, 2000);
        sg_step(&st, &f, &out);
    }
    ASSERT_EQ(out.mode, SG_MODE_DEGRADED_CH_B, "T6_isolate_ch_a_use_ch_b");
    ASSERT_EQ(out.fused_angle_mdeg, 16000, "T6_fused_ch_b_angle");
    ASSERT_TRUE((out.fault_mask & SG_FAULT_CH_A_ISOLATED) != 0u, "T6_ch_a_isolated_flag");

    /* T7: Dual-channel hardware loss -> LIMP_HOME_CENTERING -> SAFE_LOCKOUT with clutch engaged */
    sg_init(&st);
    st.actuated_angle_mdeg = 300;
    f = make_frame(0u, 30u, 2000, 0, 0, 0, 0);
    f.ch_a_hw_ok = 0u;
    f.ch_b_hw_ok = 0u;
    f.crc8 = sg_compute_e2e_crc8(&f);
    sg_step(&st, &f, &out);
    ASSERT_EQ(out.mode, SG_MODE_SAFE_LOCKOUT, "T7_dual_loss_safe_lockout");
    ASSERT_EQ(out.clutch_engaged, 1u, "T7_mechanical_clutch_engaged");

    /* T8: Recovery blocked while moving, allowed only when stationary + both sensors healthy */
    ASSERT_EQ(sg_request_recovery(&st, 10u, 1u, 1u), 0, "T8_no_recovery_while_moving");
    ASSERT_EQ(sg_request_recovery(&st, 0u, 1u, 0u),  0, "T8_no_recovery_with_faulty_sensor");
    ASSERT_EQ(sg_request_recovery(&st, 0u, 1u, 1u),  1, "T8_stationary_clean_recovery_ok");
    ASSERT_EQ(st.mode, SG_MODE_NORMAL, "T8_mode_restored_normal");

    /* T9: Torque overload flag (> 12.0 Nm) */
    sg_init(&st);
    f = make_frame(0u, 400u, 200, 200, 200, 50, 13500);
    sg_step(&st, &f, &out);
    ASSERT_TRUE((out.fault_mask & SG_FAULT_TORQUE_OVERLOAD) != 0u, "T9_torque_overload_flag");

    /* T10: 10,000-tick zero-heap endurance sweep */
    sg_init(&st);
    for (uint32_t i = 0u; i < 10000u; ++i) {
        f = make_frame((uint8_t)(i % 15u), 900u, (int32_t)((i % 40u) * 100u), 1000, 1020, 560, 1500);
        sg_step(&st, &f, &out);
    }
    ASSERT_EQ(out.tick, 10000u, "T10_10k_ticks_complete");

#ifdef SG_HEAP_WRAP
    g_trap_armed = 0;
    ASSERT_EQ(g_heap_calls, 0, "T11_zero_heap_allocations_proven");
#endif

    printf("SteerGuardQNX C11 Safety Kernel Tests: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
