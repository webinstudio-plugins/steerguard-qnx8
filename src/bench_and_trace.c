#define _POSIX_C_SOURCE 200809L
#include "steerguard_core.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static int cmp_u64(const void *a, const void *b) {
    uint64_t ua = *(const uint64_t *)a;
    uint64_t ub = *(const uint64_t *)b;
    return (ua > ub) - (ua < ub);
}

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static sg_frame_t build_golden_frame(int tick_idx) {
    sg_frame_t f;
    memset(&f, 0, sizeof(f));
    f.alive_counter = (uint8_t)(tick_idx % 15);
    f.ch_a_hw_ok = 1u;
    f.ch_b_hw_ok = 1u;

    if (tick_idx < 16) {
        /* Phase 1: Nominal highway lane change at 110 km/h */
        f.speed_dkmh = 1100u;
        f.cmd_angle_mdeg = (tick_idx + 1) * 400;
        f.ch_a_angle_mdeg = tick_idx * 400;
        f.ch_b_angle_mdeg = tick_idx * 400 + 20;
        f.yaw_rate_mdeg_s = (int32_t)(((int64_t)f.ch_a_angle_mdeg * 1100) / 1600);
        f.torque_mnm = 2100;
    } else if (tick_idx < 28) {
        /* Phase 2: Highway rollover envelope test at 130 km/h (cmd = +80 deg -> clamped to +42 deg) */
        f.speed_dkmh = 1300u;
        f.cmd_angle_mdeg = 80000;
        f.ch_a_angle_mdeg = 6400 + (tick_idx - 16) * 450;
        f.ch_b_angle_mdeg = f.ch_a_angle_mdeg - 30;
        f.yaw_rate_mdeg_s = (int32_t)(((int64_t)f.ch_a_angle_mdeg * 1300) / 1600);
        f.torque_mnm = 4800;
    } else if (tick_idx < 40) {
        /* Phase 3: CH-A stuck fault at -25 deg while CH-B + IMU yaw track +12 deg -> CH-A isolated */
        f.speed_dkmh = 1000u;
        f.cmd_angle_mdeg = 12000;
        f.ch_a_angle_mdeg = -25000;
        f.ch_b_angle_mdeg = 12000;
        f.yaw_rate_mdeg_s = 7500; /* ref = 7500*1600/1000 = 12000 */
        f.torque_mnm = 2800;
    } else if (tick_idx < 48) {
        /* Phase 4: Single transient E2E CRC bit-flip on tick 42, then clean frames */
        f.speed_dkmh = 900u;
        f.cmd_angle_mdeg = 9000;
        f.ch_a_angle_mdeg = -25000;
        f.ch_b_angle_mdeg = 9000;
        f.yaw_rate_mdeg_s = 5062;
        f.torque_mnm = 1900;
    } else {
        /* Phase 5: Dual sensor hardware loss while decelerating -> LIMP_HOME_CENTERING */
        uint16_t spd = (tick_idx < 56) ? (uint16_t)(500u - (tick_idx - 48) * 60u) : 20u;
        f.speed_dkmh = spd;
        f.cmd_angle_mdeg = 15000;
        f.ch_a_hw_ok = 0u;
        f.ch_b_hw_ok = 0u;
        f.ch_a_angle_mdeg = 0;
        f.ch_b_angle_mdeg = 0;
        f.yaw_rate_mdeg_s = 0;
        f.torque_mnm = 0;
    }

    f.crc8 = sg_compute_e2e_crc8(&f);
    if (tick_idx == 42) {
        f.crc8 ^= 0x80u; /* Inject single-bit CRC corruption */
    }
    return f;
}

int main(int argc, char **argv) {
    const char *bench_path = argc > 1 ? argv[1] : "benchmarks/ci_gcc_results.json";
    const char *trace_path = argc > 2 ? argv[2] : "benchmarks/golden_trace.json";
    const char *compiler   = argc > 3 ? argv[3] : "GCC";

    /* 1. 64-tick golden parity trace */
    sg_state_t st;
    sg_init(&st);
    FILE *tf = fopen(trace_path, "wb");
    if (!tf) {
        perror("fopen trace");
        return 1;
    }
    fprintf(tf, "{\n  \"compiler\": \"%s\",\n  \"ticks\": [\n", compiler);
    uint32_t final_hash = 0u;
    for (int i = 0; i < 64; ++i) {
        sg_frame_t f = build_golden_frame(i);
        sg_output_t out;
        sg_step(&st, &f, &out);
        final_hash = out.audit_hash;
        fprintf(tf,
            "    {\"tick\":%u,\"mode\":%d,\"mode_name\":\"%s\",\"fault_mask\":%u,"
            "\"fused_angle_mdeg\":%d,\"actuated_angle_mdeg\":%d,\"envelope_limit_mdeg\":%d,"
            "\"clutch_engaged\":%u,\"e2e_valid\":%u,\"crc8\":%u,\"audit_hash\":\"0x%08x\"}%s\n",
            out.tick, (int)out.mode, sg_mode_name(out.mode), out.fault_mask,
            out.fused_angle_mdeg, out.actuated_angle_mdeg, out.envelope_limit_mdeg,
            (unsigned)out.clutch_engaged, (unsigned)out.e2e_valid, (unsigned)f.crc8,
            out.audit_hash, (i == 63 ? "" : ","));
    }
    fprintf(tf, "  ],\n  \"final_audit_hash\": \"0x%08x\"\n}\n", final_hash);
    fclose(tf);

    /* 2. 100k-sample latency benchmark (nominal 1 kHz step + fault-isolation step) */
    enum { SAMPLES = 100000 };
    static uint64_t lat_nom[SAMPLES];
    static uint64_t lat_flt[SAMPLES];

    sg_init(&st);
    sg_frame_t fn = build_golden_frame(5);
    sg_output_t out;
    for (int i = 0; i < 1000; ++i) {
        fn.alive_counter = (uint8_t)(i % 15);
        fn.crc8 = sg_compute_e2e_crc8(&fn);
        sg_step(&st, &fn, &out);
    }
    for (int i = 0; i < SAMPLES; ++i) {
        fn.alive_counter = (uint8_t)(i % 15);
        fn.crc8 = sg_compute_e2e_crc8(&fn);
        uint64_t t0 = now_ns();
        sg_step(&st, &fn, &out);
        uint64_t t1 = now_ns();
        lat_nom[i] = t1 - t0;
    }

    sg_frame_t ff = build_golden_frame(30);
    for (int i = 0; i < SAMPLES; ++i) {
        sg_init(&st);
        uint64_t t0 = now_ns();
        sg_step(&st, &ff, &out);
        uint64_t t1 = now_ns();
        lat_flt[i] = t1 - t0;
    }

    qsort(lat_nom, SAMPLES, sizeof(uint64_t), cmp_u64);
    qsort(lat_flt, SAMPLES, sizeof(uint64_t), cmp_u64);

    FILE *bf = fopen(bench_path, "wb");
    if (!bf) {
        perror("fopen bench");
        return 1;
    }
    fprintf(bf,
        "{\n"
        "  \"compiler\": \"%s\",\n"
        "  \"samples\": %d,\n"
        "  \"budget_ns\": 1000000,\n"
        "  \"ftti_ns\": 10000000,\n"
        "  \"nominal_1khz_step_ns\": {\"p50\": %llu, \"p99\": %llu, \"p999\": %llu, \"max\": %llu},\n"
        "  \"fault_isolation_step_ns\": {\"p50\": %llu, \"p99\": %llu, \"p999\": %llu, \"max\": %llu},\n"
        "  \"golden_final_audit_hash\": \"0x%08x\"\n"
        "}\n",
        compiler, SAMPLES,
        (unsigned long long)lat_nom[SAMPLES / 2],
        (unsigned long long)lat_nom[(SAMPLES * 99) / 100],
        (unsigned long long)lat_nom[(SAMPLES * 999) / 1000],
        (unsigned long long)lat_nom[SAMPLES - 1],
        (unsigned long long)lat_flt[SAMPLES / 2],
        (unsigned long long)lat_flt[(SAMPLES * 99) / 100],
        (unsigned long long)lat_flt[(SAMPLES * 999) / 1000],
        (unsigned long long)lat_flt[SAMPLES - 1],
        final_hash);
    fclose(bf);

    printf("Benchmark (%s): nominal p50=%llu ns p99=%llu ns | fault p50=%llu ns p99=%llu ns | hash=0x%08x\n",
        compiler,
        (unsigned long long)lat_nom[SAMPLES / 2],
        (unsigned long long)lat_nom[(SAMPLES * 99) / 100],
        (unsigned long long)lat_flt[SAMPLES / 2],
        (unsigned long long)lat_flt[(SAMPLES * 99) / 100],
        final_hash);
    return 0;
}
