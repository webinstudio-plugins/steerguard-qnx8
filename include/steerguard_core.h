#ifndef STEERGUARD_CORE_H
#define STEERGUARD_CORE_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SG_TICK_RATE_HZ            1000u
#define SG_FTTI_TICKS              10u
#define SG_MAX_SLEW_NORMAL_MDEG    450
#define SG_MAX_SLEW_LIMP_MDEG      150
#define SG_DIVERGENCE_LIMIT_MDEG   2500
#define SG_DIVERGENCE_DEBOUNCE     3u
#define SG_E2E_FAIL_LIMIT          3u
#define SG_E2E_DATA_ID             0x5347u /* "SG" */
#define SG_AUDIT_FNV_INIT          0x811C9DC5u

typedef enum {
    SG_MODE_NORMAL              = 0,
    SG_MODE_DEGRADED_CH_A       = 1,
    SG_MODE_DEGRADED_CH_B       = 2,
    SG_MODE_DEGRADED_E2E_HOLD   = 3,
    SG_MODE_LIMP_HOME_CENTERING = 4,
    SG_MODE_SAFE_LOCKOUT        = 5
} sg_mode_t;

enum {
    SG_FAULT_NONE             = 0u,
    SG_FAULT_E2E_CRC          = 1u << 0,
    SG_FAULT_E2E_ALIVE        = 1u << 1,
    SG_FAULT_CH_A_HW          = 1u << 2,
    SG_FAULT_CH_B_HW          = 1u << 3,
    SG_FAULT_CH_A_ISOLATED    = 1u << 4,
    SG_FAULT_CH_B_ISOLATED    = 1u << 5,
    SG_FAULT_DUAL_SENSOR_LOSS = 1u << 6,
    SG_FAULT_ENVELOPE_CLAMPED = 1u << 7,
    SG_FAULT_SLEW_CLAMPED     = 1u << 8,
    SG_FAULT_TORQUE_OVERLOAD  = 1u << 9
};

typedef struct {
    uint8_t  alive_counter;    /* AUTOSAR E2E Profile-1 4-bit counter: 0..14 */
    uint8_t  crc8;             /* SAE-J1850 CRC-8 (poly 0x1D, init 0xFF, xor 0xFF) */
    uint8_t  ch_a_hw_ok;       /* 1 = healthy, 0 = hardware fault */
    uint8_t  ch_b_hw_ok;       /* 1 = healthy, 0 = hardware fault */
    uint16_t speed_dkmh;       /* Vehicle speed in 0.1 km/h (1300 = 130.0 km/h) */
    int16_t  torque_mnm;       /* Driver handwheel torque in mNm */
    int32_t  cmd_angle_mdeg;   /* Requested steering angle in millidegrees */
    int32_t  ch_a_angle_mdeg;  /* Primary optical/Hall sensor angle (mdeg) */
    int32_t  ch_b_angle_mdeg;  /* Redundant magnetoresistive sensor angle (mdeg) */
    int32_t  yaw_rate_mdeg_s;  /* IMU kinematic yaw-rate cross-check (mdeg/s) */
} sg_frame_t;

typedef struct {
    uint32_t tick;
    sg_mode_t mode;
    uint32_t fault_mask;
    int32_t  fused_angle_mdeg;
    int32_t  actuated_angle_mdeg;
    int32_t  envelope_limit_mdeg;
    uint8_t  clutch_engaged;   /* 1 = fail-safe mechanical steering column clutch locked */
    uint8_t  e2e_valid;
    uint32_t audit_hash;
} sg_output_t;

typedef struct {
    uint32_t  tick;
    sg_mode_t mode;
    uint32_t  latched_faults;
    int32_t   prev_fused_angle_mdeg;
    int32_t   actuated_angle_mdeg;
    uint8_t   has_prev_alive;
    uint8_t   prev_alive;
    uint8_t   e2e_err_streak;
    uint8_t   divergence_streak;
    uint8_t   ch_a_isolated;
    uint8_t   ch_b_isolated;
    uint8_t   clutch_engaged;
    uint32_t  audit_hash;
} sg_state_t;

/* Compute exact AUTOSAR E2E Profile-1 SAE-J1850 CRC-8 over frame payload + SG_E2E_DATA_ID. */
uint8_t sg_compute_e2e_crc8(const sg_frame_t *frame);

/* Piecewise-linear ISO 26262 speed-dependent rollover-safe steering envelope (mdeg). */
int32_t sg_max_angle_mdeg(uint16_t speed_dkmh);

/* Initialize or reset deterministic zero-heap supervisor state. */
void sg_init(sg_state_t *st);

/* Execute one deterministic 1 kHz (1 ms) supervision tick. Zero heap allocations. */
void sg_step(sg_state_t *st, const sg_frame_t *frame, sg_output_t *out);

/* Safe manual recovery from SAFE_LOCKOUT only when stationary and sensors clean. */
int sg_request_recovery(sg_state_t *st, uint16_t speed_dkmh, uint8_t ch_a_hw_ok, uint8_t ch_b_hw_ok);

const char *sg_mode_name(sg_mode_t mode);

#ifdef __cplusplus
}
#endif

#endif /* STEERGUARD_CORE_H */
