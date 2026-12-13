// SteerGuardQNX 8.0 — Bit-Exact JavaScript Twin of src/steerguard_core.c
// Uses pure 32-bit integer arithmetic (Math.trunc / Math.imul / >>> 0) and BigInt for 64-bit kinematic division.

export const SG_E2E_DATA_ID = 0x5347;
export const SG_AUDIT_FNV_INIT = 0x811c9dc5;
export const SG_MAX_SLEW_NORMAL_MDEG = 450;
export const SG_MAX_SLEW_LIMP_MDEG = 150;
export const SG_DIVERGENCE_LIMIT_MDEG = 2500;
export const SG_DIVERGENCE_DEBOUNCE = 3;
export const SG_E2E_FAIL_LIMIT = 3;

export const SG_MODE = {
  NORMAL: 0,
  DEGRADED_CH_A: 1,
  DEGRADED_CH_B: 2,
  DEGRADED_E2E_HOLD: 3,
  LIMP_HOME_CENTERING: 4,
  SAFE_LOCKOUT: 5,
};

export const SG_MODE_NAMES = [
  'NORMAL',
  'DEGRADED_CH_A',
  'DEGRADED_CH_B',
  'DEGRADED_E2E_HOLD',
  'LIMP_HOME_CENTERING',
  'SAFE_LOCKOUT',
];

export const SG_FAULT = {
  NONE: 0,
  E2E_CRC: 1 << 0,
  E2E_ALIVE: 1 << 1,
  CH_A_HW: 1 << 2,
  CH_B_HW: 1 << 3,
  CH_A_ISOLATED: 1 << 4,
  CH_B_ISOLATED: 1 << 5,
  DUAL_SENSOR_LOSS: 1 << 6,
  ENVELOPE_CLAMPED: 1 << 7,
  SLEW_CLAMPED: 1 << 8,
  TORQUE_OVERLOAD: 1 << 9,
};

function crc8Update(crc, byte) {
  let c = (crc ^ (byte & 0xff)) & 0xff;
  for (let bit = 0; bit < 8; bit++) {
    c = (c & 0x80) !== 0 ? (((c << 1) ^ 0x1d) & 0xff) : ((c << 1) & 0xff);
  }
  return c;
}

function crc8FeedU16(crc, v) {
  const u = v & 0xffff;
  crc = crc8Update(crc, u & 0xff);
  crc = crc8Update(crc, (u >>> 8) & 0xff);
  return crc;
}

function crc8FeedU32(crc, v) {
  const u = v >>> 0;
  crc = crc8Update(crc, u & 0xff);
  crc = crc8Update(crc, (u >>> 8) & 0xff);
  crc = crc8Update(crc, (u >>> 16) & 0xff);
  crc = crc8Update(crc, (u >>> 24) & 0xff);
  return crc;
}

export function sgComputeE2eCrc8(frame) {
  let crc = 0xff;
  crc = crc8FeedU16(crc, SG_E2E_DATA_ID);
  crc = crc8Update(crc, frame.alive_counter & 0xff);
  crc = crc8Update(crc, frame.ch_a_hw_ok ? 1 : 0);
  crc = crc8Update(crc, frame.ch_b_hw_ok ? 1 : 0);
  crc = crc8FeedU16(crc, frame.speed_dkmh);
  crc = crc8FeedU16(crc, frame.torque_mnm);
  crc = crc8FeedU32(crc, frame.cmd_angle_mdeg);
  crc = crc8FeedU32(crc, frame.ch_a_angle_mdeg);
  crc = crc8FeedU32(crc, frame.ch_b_angle_mdeg);
  crc = crc8FeedU32(crc, frame.yaw_rate_mdeg_s);
  return (crc ^ 0xff) & 0xff;
}

export function sgMaxAngleMdeg(speedDkmh) {
  const s = speedDkmh & 0xffff;
  if (s <= 150) return 540000;
  if (s <= 600) return 540000 - Math.trunc(((s - 150) * 360000) / 450);
  if (s <= 1300) return 180000 - Math.trunc(((s - 600) * 138000) / 700);
  return 42000;
}

function fnv1aFeedU32(h, v) {
  let out = h >>> 0;
  const u = v >>> 0;
  for (let i = 0; i < 4; i++) {
    out = (out ^ ((u >>> (i * 8)) & 0xff)) >>> 0;
    out = Math.imul(out, 0x01000193) >>> 0;
  }
  return out;
}

export function sgHex32(u) {
  return '0x' + (u >>> 0).toString(16).padStart(8, '0');
}

export function sgInit() {
  return {
    tick: 0,
    mode: SG_MODE.NORMAL,
    latched_faults: 0,
    prev_fused_angle_mdeg: 0,
    actuated_angle_mdeg: 0,
    has_prev_alive: 0,
    prev_alive: 0,
    e2e_err_streak: 0,
    divergence_streak: 0,
    ch_a_isolated: 0,
    ch_b_isolated: 0,
    clutch_engaged: 0,
    audit_hash: SG_AUDIT_FNV_INIT,
  };
}

export function sgStep(st, frame) {
  st.tick = (st.tick + 1) >>> 0;
  let faults = 0;
  const env = sgMaxAngleMdeg(frame.speed_dkmh);

  const expectedCrc = sgComputeE2eCrc8(frame);
  const crcOk = expectedCrc === (frame.crc8 & 0xff) ? 1 : 0;
  let aliveOk = 1;
  if ((frame.alive_counter & 0xff) > 14) {
    aliveOk = 0;
  } else if (st.has_prev_alive) {
    const delta = ((frame.alive_counter & 0xff) + 15 - st.prev_alive) % 15;
    if (delta === 0 || delta > 2) {
      aliveOk = 0;
    }
  }

  if (!crcOk) faults = (faults | SG_FAULT.E2E_CRC) >>> 0;
  if (!aliveOk) faults = (faults | SG_FAULT.E2E_ALIVE) >>> 0;

  const e2eValid = crcOk && aliveOk ? 1 : 0;
  if (e2eValid) {
    st.has_prev_alive = 1;
    st.prev_alive = frame.alive_counter & 0xff;
    st.e2e_err_streak = 0;
  } else if (st.e2e_err_streak < 255) {
    st.e2e_err_streak += 1;
  }

  if (st.mode === SG_MODE.SAFE_LOCKOUT) {
    st.clutch_engaged = 1;
    faults = (faults | st.latched_faults) >>> 0;
    let h = st.audit_hash;
    h = fnv1aFeedU32(h, st.tick);
    h = fnv1aFeedU32(h, st.mode);
    h = fnv1aFeedU32(h, faults);
    h = fnv1aFeedU32(h, st.actuated_angle_mdeg);
    h = fnv1aFeedU32(h, st.prev_fused_angle_mdeg);
    h = fnv1aFeedU32(h, env);
    h = fnv1aFeedU32(h, frame.crc8 & 0xff);
    st.audit_hash = h;
    return {
      tick: st.tick,
      mode: st.mode,
      mode_name: SG_MODE_NAMES[st.mode],
      fault_mask: faults,
      fused_angle_mdeg: st.prev_fused_angle_mdeg,
      actuated_angle_mdeg: st.actuated_angle_mdeg,
      envelope_limit_mdeg: env,
      clutch_engaged: 1,
      e2e_valid: e2eValid,
      audit_hash: h,
      audit_hex: sgHex32(h),
    };
  }

  if (Math.abs(frame.torque_mnm | 0) > 12000) {
    faults = (faults | SG_FAULT.TORQUE_OVERLOAD) >>> 0;
  }

  if (!e2eValid) {
    if (st.e2e_err_streak >= SG_E2E_FAIL_LIMIT) {
      st.mode = SG_MODE.LIMP_HOME_CENTERING;
      st.latched_faults = (st.latched_faults | (faults & (SG_FAULT.E2E_CRC | SG_FAULT.E2E_ALIVE))) >>> 0;
    } else if (st.mode !== SG_MODE.LIMP_HOME_CENTERING) {
      st.mode = SG_MODE.DEGRADED_E2E_HOLD;
    }
  }

  let fused = st.prev_fused_angle_mdeg;
  if (e2eValid && st.mode !== SG_MODE.LIMP_HOME_CENTERING) {
    let aOk = frame.ch_a_hw_ok && !st.ch_a_isolated ? 1 : 0;
    let bOk = frame.ch_b_hw_ok && !st.ch_b_isolated ? 1 : 0;
    if (!frame.ch_a_hw_ok) faults = (faults | SG_FAULT.CH_A_HW) >>> 0;
    if (!frame.ch_b_hw_ok) faults = (faults | SG_FAULT.CH_B_HW) >>> 0;

    if (aOk && bOk) {
      const diff = Math.abs((frame.ch_a_angle_mdeg | 0) - (frame.ch_b_angle_mdeg | 0));
      if (diff > SG_DIVERGENCE_LIMIT_MDEG) {
        if (st.divergence_streak < 255) st.divergence_streak += 1;
        if (st.divergence_streak >= SG_DIVERGENCE_DEBOUNCE) {
          let refAngle = st.prev_fused_angle_mdeg;
          if ((frame.speed_dkmh & 0xffff) >= 100) {
            refAngle = Number((BigInt(frame.yaw_rate_mdeg_s | 0) * 1600n) / BigInt(frame.speed_dkmh & 0xffff));
          }
          const errA = Math.abs((frame.ch_a_angle_mdeg | 0) - refAngle);
          const errB = Math.abs((frame.ch_b_angle_mdeg | 0) - refAngle);
          if (errA + 1500 < errB) {
            st.ch_b_isolated = 1;
            st.latched_faults = (st.latched_faults | SG_FAULT.CH_B_ISOLATED) >>> 0;
            bOk = 0;
          } else if (errB + 1500 < errA) {
            st.ch_a_isolated = 1;
            st.latched_faults = (st.latched_faults | SG_FAULT.CH_A_ISOLATED) >>> 0;
            aOk = 0;
          } else {
            st.ch_a_isolated = 1;
            st.ch_b_isolated = 1;
            st.latched_faults = (st.latched_faults | SG_FAULT.DUAL_SENSOR_LOSS) >>> 0;
            aOk = 0;
            bOk = 0;
          }
        }
      } else {
        st.divergence_streak = 0;
      }
    }

    if (aOk && bOk) {
      fused = Math.trunc(((frame.ch_a_angle_mdeg | 0) + (frame.ch_b_angle_mdeg | 0)) / 2);
      st.mode = SG_MODE.NORMAL;
    } else if (aOk && !bOk) {
      fused = frame.ch_a_angle_mdeg | 0;
      st.mode = SG_MODE.DEGRADED_CH_A;
      faults = (faults | SG_FAULT.CH_B_ISOLATED) >>> 0;
    } else if (!aOk && bOk) {
      fused = frame.ch_b_angle_mdeg | 0;
      st.mode = SG_MODE.DEGRADED_CH_B;
      faults = (faults | SG_FAULT.CH_A_ISOLATED) >>> 0;
    } else {
      st.mode = SG_MODE.LIMP_HOME_CENTERING;
      st.latched_faults = (st.latched_faults | SG_FAULT.DUAL_SENSOR_LOSS) >>> 0;
      faults = (faults | SG_FAULT.DUAL_SENSOR_LOSS) >>> 0;
    }
  }

  if (st.ch_a_isolated) faults = (faults | SG_FAULT.CH_A_ISOLATED) >>> 0;
  if (st.ch_b_isolated) faults = (faults | SG_FAULT.CH_B_ISOLATED) >>> 0;
  faults = (faults | st.latched_faults) >>> 0;
  st.prev_fused_angle_mdeg = fused;

  let target = st.actuated_angle_mdeg;
  let slewLimit = SG_MAX_SLEW_NORMAL_MDEG;

  if (st.mode === SG_MODE.LIMP_HOME_CENTERING) {
    target = 0;
    slewLimit = SG_MAX_SLEW_LIMP_MDEG;
  } else if (st.mode === SG_MODE.DEGRADED_E2E_HOLD) {
    target = st.actuated_angle_mdeg;
    slewLimit = SG_MAX_SLEW_LIMP_MDEG;
  } else {
    target = frame.cmd_angle_mdeg | 0;
    const clamped = Math.max(-env, Math.min(env, target));
    if (clamped !== target) {
      faults = (faults | SG_FAULT.ENVELOPE_CLAMPED) >>> 0;
      target = clamped;
    }
  }

  const deltaCmd = target - st.actuated_angle_mdeg;
  if (deltaCmd > slewLimit) {
    st.actuated_angle_mdeg += slewLimit;
    faults = (faults | SG_FAULT.SLEW_CLAMPED) >>> 0;
  } else if (deltaCmd < -slewLimit) {
    st.actuated_angle_mdeg -= slewLimit;
    faults = (faults | SG_FAULT.SLEW_CLAMPED) >>> 0;
  } else {
    st.actuated_angle_mdeg = target;
  }

  if (st.mode === SG_MODE.LIMP_HOME_CENTERING
      && Math.abs(st.actuated_angle_mdeg) <= 500
      && (frame.speed_dkmh & 0xffff) <= 50) {
    st.mode = SG_MODE.SAFE_LOCKOUT;
    st.clutch_engaged = 1;
  }

  let h = st.audit_hash;
  h = fnv1aFeedU32(h, st.tick);
  h = fnv1aFeedU32(h, st.mode);
  h = fnv1aFeedU32(h, faults);
  h = fnv1aFeedU32(h, st.actuated_angle_mdeg);
  h = fnv1aFeedU32(h, fused);
  h = fnv1aFeedU32(h, env);
  h = fnv1aFeedU32(h, frame.crc8 & 0xff);
  st.audit_hash = h;

  return {
    tick: st.tick,
    mode: st.mode,
    mode_name: SG_MODE_NAMES[st.mode],
    fault_mask: faults,
    fused_angle_mdeg: fused,
    actuated_angle_mdeg: st.actuated_angle_mdeg,
    envelope_limit_mdeg: env,
    clutch_engaged: st.clutch_engaged,
    e2e_valid: e2eValid,
    audit_hash: h,
    audit_hex: sgHex32(h),
  };
}

export function sgRequestRecovery(st, speedDkmh, chAHwOk, chBHwOk) {
  if ((speedDkmh & 0xffff) > 0 || !chAHwOk || !chBHwOk) return false;
  st.mode = SG_MODE.NORMAL;
  st.latched_faults = 0;
  st.e2e_err_streak = 0;
  st.divergence_streak = 0;
  st.ch_a_isolated = 0;
  st.ch_b_isolated = 0;
  st.clutch_engaged = 0;
  st.has_prev_alive = 0;
  return true;
}

export function buildGoldenFrame(tickIdx) {
  const f = {
    alive_counter: tickIdx % 15,
    ch_a_hw_ok: 1,
    ch_b_hw_ok: 1,
    speed_dkmh: 0,
    torque_mnm: 0,
    cmd_angle_mdeg: 0,
    ch_a_angle_mdeg: 0,
    ch_b_angle_mdeg: 0,
    yaw_rate_mdeg_s: 0,
    crc8: 0,
  };

  if (tickIdx < 16) {
    f.speed_dkmh = 1100;
    f.cmd_angle_mdeg = (tickIdx + 1) * 400;
    f.ch_a_angle_mdeg = tickIdx * 400;
    f.ch_b_angle_mdeg = tickIdx * 400 + 20;
    f.yaw_rate_mdeg_s = Number((BigInt(f.ch_a_angle_mdeg) * 1100n) / 1600n);
    f.torque_mnm = 2100;
  } else if (tickIdx < 28) {
    f.speed_dkmh = 1300;
    f.cmd_angle_mdeg = 80000;
    f.ch_a_angle_mdeg = 6400 + (tickIdx - 16) * 450;
    f.ch_b_angle_mdeg = f.ch_a_angle_mdeg - 30;
    f.yaw_rate_mdeg_s = Number((BigInt(f.ch_a_angle_mdeg) * 1300n) / 1600n);
    f.torque_mnm = 4800;
  } else if (tickIdx < 40) {
    f.speed_dkmh = 1000;
    f.cmd_angle_mdeg = 12000;
    f.ch_a_angle_mdeg = -25000;
    f.ch_b_angle_mdeg = 12000;
    f.yaw_rate_mdeg_s = 7500;
    f.torque_mnm = 2800;
  } else if (tickIdx < 48) {
    f.speed_dkmh = 900;
    f.cmd_angle_mdeg = 9000;
    f.ch_a_angle_mdeg = -25000;
    f.ch_b_angle_mdeg = 9000;
    f.yaw_rate_mdeg_s = 5062;
    f.torque_mnm = 1900;
  } else {
    f.speed_dkmh = tickIdx < 56 ? 500 - (tickIdx - 48) * 60 : 20;
    f.cmd_angle_mdeg = 15000;
    f.ch_a_hw_ok = 0;
    f.ch_b_hw_ok = 0;
    f.ch_a_angle_mdeg = 0;
    f.ch_b_angle_mdeg = 0;
    f.yaw_rate_mdeg_s = 0;
    f.torque_mnm = 0;
  }

  f.crc8 = sgComputeE2eCrc8(f);
  if (tickIdx === 42) {
    f.crc8 = (f.crc8 ^ 0x80) & 0xff;
  }
  return f;
}

export function decodeFaultNames(mask) {
  const names = [];
  if (mask & SG_FAULT.E2E_CRC) names.push('E2E_CRC8');
  if (mask & SG_FAULT.E2E_ALIVE) names.push('E2E_ALIVE');
  if (mask & SG_FAULT.CH_A_HW) names.push('CH_A_HW');
  if (mask & SG_FAULT.CH_B_HW) names.push('CH_B_HW');
  if (mask & SG_FAULT.CH_A_ISOLATED) names.push('CH_A_ISOLATED');
  if (mask & SG_FAULT.CH_B_ISOLATED) names.push('CH_B_ISOLATED');
  if (mask & SG_FAULT.DUAL_SENSOR_LOSS) names.push('DUAL_SENSOR_LOSS');
  if (mask & SG_FAULT.ENVELOPE_CLAMPED) names.push('ENVELOPE_CLAMPED');
  if (mask & SG_FAULT.SLEW_CLAMPED) names.push('SLEW_CLAMPED');
  if (mask & SG_FAULT.TORQUE_OVERLOAD) names.push('TORQUE_OVERLOAD');
  return names;
}
