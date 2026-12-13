#include "steerguard_core.h"

static uint8_t crc8_sae_j1850_update(uint8_t crc, uint8_t byte) {
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit) {
        if ((crc & 0x80u) != 0u) {
            crc = (uint8_t)((crc << 1u) ^ 0x1Du);
        } else {
            crc = (uint8_t)(crc << 1u);
        }
    }
    return crc;
}

static uint8_t crc8_feed_u16_le(uint8_t crc, uint16_t v) {
    crc = crc8_sae_j1850_update(crc, (uint8_t)(v & 0xFFu));
    crc = crc8_sae_j1850_update(crc, (uint8_t)((v >> 8u) & 0xFFu));
    return crc;
}

static uint8_t crc8_feed_u32_le(uint8_t crc, uint32_t v) {
    crc = crc8_sae_j1850_update(crc, (uint8_t)(v & 0xFFu));
    crc = crc8_sae_j1850_update(crc, (uint8_t)((v >> 8u) & 0xFFu));
    crc = crc8_sae_j1850_update(crc, (uint8_t)((v >> 16u) & 0xFFu));
    crc = crc8_sae_j1850_update(crc, (uint8_t)((v >> 24u) & 0xFFu));
    return crc;
}

uint8_t sg_compute_e2e_crc8(const sg_frame_t *frame) {
    if (frame == NULL) {
        return 0u;
    }
    uint8_t crc = 0xFFu;
    crc = crc8_feed_u16_le(crc, SG_E2E_DATA_ID);
    crc = crc8_sae_j1850_update(crc, frame->alive_counter);
    crc = crc8_sae_j1850_update(crc, frame->ch_a_hw_ok ? 1u : 0u);
    crc = crc8_sae_j1850_update(crc, frame->ch_b_hw_ok ? 1u : 0u);
    crc = crc8_feed_u16_le(crc, frame->speed_dkmh);
    crc = crc8_feed_u16_le(crc, (uint16_t)frame->torque_mnm);
    crc = crc8_feed_u32_le(crc, (uint32_t)frame->cmd_angle_mdeg);
    crc = crc8_feed_u32_le(crc, (uint32_t)frame->ch_a_angle_mdeg);
    crc = crc8_feed_u32_le(crc, (uint32_t)frame->ch_b_angle_mdeg);
    crc = crc8_feed_u32_le(crc, (uint32_t)frame->yaw_rate_mdeg_s);
    return (uint8_t)(crc ^ 0xFFu);
}

int32_t sg_max_angle_mdeg(uint16_t speed_dkmh) {
    if (speed_dkmh <= 150u) {
        return 540000;
    }
    if (speed_dkmh <= 600u) {
        int32_t dv = (int32_t)(speed_dkmh - 150u);
        return 540000 - (dv * 360000) / 450;
    }
    if (speed_dkmh <= 1300u) {
        int32_t dv = (int32_t)(speed_dkmh - 600u);
        return 180000 - (dv * 138000) / 700;
    }
    return 42000;
}

static int32_t sg_abs32(int32_t x) {
    return x < 0 ? -x : x;
}

static int32_t sg_clamp32(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static uint32_t fnv1a_feed_u32(uint32_t h, uint32_t v) {
    for (int i = 0; i < 4; ++i) {
        h ^= (v >> (uint32_t)(i * 8)) & 0xFFu;
        h *= 0x01000193u;
    }
    return h;
}

void sg_init(sg_state_t *st) {
    if (st == NULL) {
        return;
    }
    st->tick = 0u;
    st->mode = SG_MODE_NORMAL;
    st->latched_faults = SG_FAULT_NONE;
    st->prev_fused_angle_mdeg = 0;
    st->actuated_angle_mdeg = 0;
    st->has_prev_alive = 0u;
    st->prev_alive = 0u;
    st->e2e_err_streak = 0u;
    st->divergence_streak = 0u;
    st->ch_a_isolated = 0u;
    st->ch_b_isolated = 0u;
    st->clutch_engaged = 0u;
    st->audit_hash = SG_AUDIT_FNV_INIT;
}

void sg_step(sg_state_t *st, const sg_frame_t *frame, sg_output_t *out) {
    if (st == NULL || frame == NULL || out == NULL) {
        return;
    }

    st->tick += 1u;
    uint32_t faults = SG_FAULT_NONE;
    int32_t env = sg_max_angle_mdeg(frame->speed_dkmh);

    /* 1. AUTOSAR E2E Profile-1 verification */
    uint8_t expected_crc = sg_compute_e2e_crc8(frame);
    uint8_t crc_ok = (expected_crc == frame->crc8) ? 1u : 0u;
    uint8_t alive_ok = 1u;
    if (frame->alive_counter > 14u) {
        alive_ok = 0u;
    } else if (st->has_prev_alive) {
        uint8_t delta = (uint8_t)((frame->alive_counter + 15u - st->prev_alive) % 15u);
        if (delta == 0u || delta > 2u) {
            alive_ok = 0u;
        }
    }

    if (!crc_ok) faults |= SG_FAULT_E2E_CRC;
    if (!alive_ok) faults |= SG_FAULT_E2E_ALIVE;

    uint8_t e2e_valid = (crc_ok && alive_ok) ? 1u : 0u;
    if (e2e_valid) {
        st->has_prev_alive = 1u;
        st->prev_alive = frame->alive_counter;
        st->e2e_err_streak = 0u;
    } else {
        if (st->e2e_err_streak < 255u) {
            st->e2e_err_streak += 1u;
        }
    }

    /* 2. Safe lockout stays latched until explicit stationary recovery */
    if (st->mode == SG_MODE_SAFE_LOCKOUT) {
        st->clutch_engaged = 1u;
        faults |= st->latched_faults;
        out->tick = st->tick;
        out->mode = st->mode;
        out->fault_mask = faults;
        out->fused_angle_mdeg = st->prev_fused_angle_mdeg;
        out->actuated_angle_mdeg = st->actuated_angle_mdeg;
        out->envelope_limit_mdeg = env;
        out->clutch_engaged = 1u;
        out->e2e_valid = e2e_valid;
        uint32_t h = st->audit_hash;
        h = fnv1a_feed_u32(h, out->tick);
        h = fnv1a_feed_u32(h, (uint32_t)out->mode);
        h = fnv1a_feed_u32(h, out->fault_mask);
        h = fnv1a_feed_u32(h, (uint32_t)out->actuated_angle_mdeg);
        h = fnv1a_feed_u32(h, (uint32_t)out->fused_angle_mdeg);
        h = fnv1a_feed_u32(h, (uint32_t)out->envelope_limit_mdeg);
        h = fnv1a_feed_u32(h, (uint32_t)frame->crc8);
        st->audit_hash = h;
        out->audit_hash = h;
        return;
    }

    /* 3. Torque overload monitoring (> 12.0 Nm) */
    if (sg_abs32((int32_t)frame->torque_mnm) > 12000) {
        faults |= SG_FAULT_TORQUE_OVERLOAD;
    }

    /* 4. E2E fault handling */
    if (!e2e_valid) {
        if (st->e2e_err_streak >= SG_E2E_FAIL_LIMIT) {
            st->mode = SG_MODE_LIMP_HOME_CENTERING;
            st->latched_faults |= (faults & (SG_FAULT_E2E_CRC | SG_FAULT_E2E_ALIVE));
        } else if (st->mode != SG_MODE_LIMP_HOME_CENTERING) {
            st->mode = SG_MODE_DEGRADED_E2E_HOLD;
        }
    }

    /* 5. Dual-channel asymmetric sensor voting + kinematic CH-C cross-check */
    int32_t fused = st->prev_fused_angle_mdeg;
    if (e2e_valid && st->mode != SG_MODE_LIMP_HOME_CENTERING) {
        uint8_t a_ok = (frame->ch_a_hw_ok != 0u && st->ch_a_isolated == 0u) ? 1u : 0u;
        uint8_t b_ok = (frame->ch_b_hw_ok != 0u && st->ch_b_isolated == 0u) ? 1u : 0u;
        if (!frame->ch_a_hw_ok) faults |= SG_FAULT_CH_A_HW;
        if (!frame->ch_b_hw_ok) faults |= SG_FAULT_CH_B_HW;

        if (a_ok && b_ok) {
            int32_t diff = sg_abs32(frame->ch_a_angle_mdeg - frame->ch_b_angle_mdeg);
            if (diff > SG_DIVERGENCE_LIMIT_MDEG) {
                if (st->divergence_streak < 255u) {
                    st->divergence_streak += 1u;
                }
                if (st->divergence_streak >= SG_DIVERGENCE_DEBOUNCE) {
                    int32_t ref_angle = st->prev_fused_angle_mdeg;
                    if (frame->speed_dkmh >= 100u) {
                        ref_angle = (int32_t)(((int64_t)frame->yaw_rate_mdeg_s * 1600) / (int64_t)frame->speed_dkmh);
                    }
                    int32_t err_a = sg_abs32(frame->ch_a_angle_mdeg - ref_angle);
                    int32_t err_b = sg_abs32(frame->ch_b_angle_mdeg - ref_angle);
                    if (err_a + 1500 < err_b) {
                        st->ch_b_isolated = 1u;
                        st->latched_faults |= SG_FAULT_CH_B_ISOLATED;
                        b_ok = 0u;
                    } else if (err_b + 1500 < err_a) {
                        st->ch_a_isolated = 1u;
                        st->latched_faults |= SG_FAULT_CH_A_ISOLATED;
                        a_ok = 0u;
                    } else {
                        st->ch_a_isolated = 1u;
                        st->ch_b_isolated = 1u;
                        st->latched_faults |= SG_FAULT_DUAL_SENSOR_LOSS;
                        a_ok = 0u;
                        b_ok = 0u;
                    }
                }
            } else {
                st->divergence_streak = 0u;
            }
        }

        if (a_ok && b_ok) {
            fused = (frame->ch_a_angle_mdeg + frame->ch_b_angle_mdeg) / 2;
            st->mode = SG_MODE_NORMAL;
        } else if (a_ok && !b_ok) {
            fused = frame->ch_a_angle_mdeg;
            st->mode = SG_MODE_DEGRADED_CH_A;
            faults |= SG_FAULT_CH_B_ISOLATED;
        } else if (!a_ok && b_ok) {
            fused = frame->ch_b_angle_mdeg;
            st->mode = SG_MODE_DEGRADED_CH_B;
            faults |= SG_FAULT_CH_A_ISOLATED;
        } else {
            st->mode = SG_MODE_LIMP_HOME_CENTERING;
            st->latched_faults |= SG_FAULT_DUAL_SENSOR_LOSS;
            faults |= SG_FAULT_DUAL_SENSOR_LOSS;
        }
    }

    if (st->ch_a_isolated) faults |= SG_FAULT_CH_A_ISOLATED;
    if (st->ch_b_isolated) faults |= SG_FAULT_CH_B_ISOLATED;
    faults |= st->latched_faults;
    st->prev_fused_angle_mdeg = fused;

    /* 6. Command target selection + speed-dependent envelope + slew-rate limiter */
    int32_t target = st->actuated_angle_mdeg;
    int32_t slew_limit = SG_MAX_SLEW_NORMAL_MDEG;

    if (st->mode == SG_MODE_LIMP_HOME_CENTERING) {
        target = 0;
        slew_limit = SG_MAX_SLEW_LIMP_MDEG;
    } else if (st->mode == SG_MODE_DEGRADED_E2E_HOLD) {
        target = st->actuated_angle_mdeg;
        slew_limit = SG_MAX_SLEW_LIMP_MDEG;
    } else {
        target = frame->cmd_angle_mdeg;
        int32_t clamped = sg_clamp32(target, -env, env);
        if (clamped != target) {
            faults |= SG_FAULT_ENVELOPE_CLAMPED;
            target = clamped;
        }
    }

    int32_t delta_cmd = target - st->actuated_angle_mdeg;
    if (delta_cmd > slew_limit) {
        st->actuated_angle_mdeg += slew_limit;
        faults |= SG_FAULT_SLEW_CLAMPED;
    } else if (delta_cmd < -slew_limit) {
        st->actuated_angle_mdeg -= slew_limit;
        faults |= SG_FAULT_SLEW_CLAMPED;
    } else {
        st->actuated_angle_mdeg = target;
    }

    /* Engage mechanical fail-safe steering column clutch once centered & slow in limp-home */
    if (st->mode == SG_MODE_LIMP_HOME_CENTERING
        && sg_abs32(st->actuated_angle_mdeg) <= 500
        && frame->speed_dkmh <= 50u) {
        st->mode = SG_MODE_SAFE_LOCKOUT;
        st->clutch_engaged = 1u;
    }

    /* 7. Populate output & advance tamper-evident FNV-1a audit chain */
    out->tick = st->tick;
    out->mode = st->mode;
    out->fault_mask = faults;
    out->fused_angle_mdeg = fused;
    out->actuated_angle_mdeg = st->actuated_angle_mdeg;
    out->envelope_limit_mdeg = env;
    out->clutch_engaged = st->clutch_engaged;
    out->e2e_valid = e2e_valid;

    uint32_t h = st->audit_hash;
    h = fnv1a_feed_u32(h, out->tick);
    h = fnv1a_feed_u32(h, (uint32_t)out->mode);
    h = fnv1a_feed_u32(h, out->fault_mask);
    h = fnv1a_feed_u32(h, (uint32_t)out->actuated_angle_mdeg);
    h = fnv1a_feed_u32(h, (uint32_t)out->fused_angle_mdeg);
    h = fnv1a_feed_u32(h, (uint32_t)out->envelope_limit_mdeg);
    h = fnv1a_feed_u32(h, (uint32_t)frame->crc8);
    st->audit_hash = h;
    out->audit_hash = h;
}

int sg_request_recovery(sg_state_t *st, uint16_t speed_dkmh, uint8_t ch_a_hw_ok, uint8_t ch_b_hw_ok) {
    if (st == NULL) {
        return 0;
    }
    if (speed_dkmh > 0u || ch_a_hw_ok == 0u || ch_b_hw_ok == 0u) {
        return 0;
    }
    st->mode = SG_MODE_NORMAL;
    st->latched_faults = SG_FAULT_NONE;
    st->e2e_err_streak = 0u;
    st->divergence_streak = 0u;
    st->ch_a_isolated = 0u;
    st->ch_b_isolated = 0u;
    st->clutch_engaged = 0u;
    st->has_prev_alive = 0u;
    return 1;
}

const char *sg_mode_name(sg_mode_t mode) {
    switch (mode) {
        case SG_MODE_NORMAL:              return "NORMAL";
        case SG_MODE_DEGRADED_CH_A:       return "DEGRADED_CH_A";
        case SG_MODE_DEGRADED_CH_B:       return "DEGRADED_CH_B";
        case SG_MODE_DEGRADED_E2E_HOLD:   return "DEGRADED_E2E_HOLD";
        case SG_MODE_LIMP_HOME_CENTERING: return "LIMP_HOME_CENTERING";
        case SG_MODE_SAFE_LOCKOUT:        return "SAFE_LOCKOUT";
        default:                          return "UNKNOWN";
    }
}
