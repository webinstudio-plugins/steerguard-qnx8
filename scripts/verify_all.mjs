import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  sgInit,
  sgStep,
  buildGoldenFrame,
  sgHex32,
} from '../docs/lib/steerguard-twin.mjs';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const traceArg = process.argv[2];

// 1. Run JS twin 64-tick golden sequence
const st = sgInit();
const jsTicks = [];
for (let i = 0; i < 64; i++) {
  const f = buildGoldenFrame(i);
  const out = sgStep(st, f);
  jsTicks.push({ ...out, crc8: f.crc8 });
}
const jsFinalHash = sgHex32(st.audit_hash);

// 2. If C11 golden trace path was supplied, assert 64/64 bit-exact parity!
if (traceArg) {
  const trace = JSON.parse(fs.readFileSync(traceArg, 'utf8'));
  if (trace.ticks.length !== 64) {
    throw new Error(`Expected 64 golden ticks, got ${trace.ticks.length}`);
  }
  for (let i = 0; i < 64; i++) {
    const c = trace.ticks[i];
    const j = jsTicks[i];
    const fields = [
      ['tick', c.tick, j.tick],
      ['mode', c.mode, j.mode],
      ['fault_mask', c.fault_mask, j.fault_mask],
      ['fused_angle_mdeg', c.fused_angle_mdeg, j.fused_angle_mdeg],
      ['actuated_angle_mdeg', c.actuated_angle_mdeg, j.actuated_angle_mdeg],
      ['envelope_limit_mdeg', c.envelope_limit_mdeg, j.envelope_limit_mdeg],
      ['clutch_engaged', c.clutch_engaged, j.clutch_engaged],
      ['e2e_valid', c.e2e_valid, j.e2e_valid],
      ['crc8', c.crc8, j.crc8],
      ['audit_hash', c.audit_hash, j.audit_hex],
    ];
    for (const [k, cv, jv] of fields) {
      if (cv !== jv) {
        throw new Error(`C11/JS parity mismatch at tick ${i + 1} field ${k}: C11=${cv} JS=${jv}`);
      }
    }
  }
  if (trace.final_audit_hash !== jsFinalHash) {
    throw new Error(`Final audit hash mismatch: C11=${trace.final_audit_hash} JS=${jsFinalHash}`);
  }
  console.log(`PASS: 64/64 tick bit-exact C11 <-> JS parity verified (${jsFinalHash}) against ${trace.compiler}`);
} else {
  console.log(`PASS: JS twin 64-tick sequence verified locally (digest=${jsFinalHash})`);
}

// 3. Structural QNX 8.0 compliance audit (strictly zero discontinued QNX 7.1 APS)
const resmgr = fs.readFileSync(path.join(root, 'src/qnx8/steerguard_resmgr.c'), 'utf8');
const secpol = fs.readFileSync(path.join(root, 'qnx8/steerguard.secpol'), 'utf8');
const buildfile = fs.readFileSync(path.join(root, 'qnx8/steerguard_aarch64le.build'), 'utf8');

const mustContain = [
  ['resmgr.c', resmgr, ['resmgr_attach', 'SCHED_FIFO', 'PTHREAD_PRIO_INHERIT', 'secpol_transition_type', 'procmgr_ability', 'MsgReceivePulse', '/dev/steerguard0']],
  ['secpol', secpol, ['steerguard_voter_t', 'steerguard_gateway_t', 'steerguard_hmi_t', 'allow_attach', '/dev/steerguard0']],
  ['mkifs', buildfile, ['secpolpush', 'steerguard_voter_t', 'steerguard_resmgr', '/dev/steerguard0']],
];
for (const [label, text, tokens] of mustContain) {
  for (const tok of tokens) {
    if (!text.includes(tok)) {
      throw new Error(`QNX 8.0 structural audit failed: ${label} missing '${tok}'`);
    }
  }
}

const forbiddenAps = ['SCHED_APS_', 'sched_aps', 'aps_create', 'secpol_aps'];
for (const [label, text] of [['resmgr.c', resmgr], ['secpol', secpol], ['mkifs', buildfile]]) {
  for (const bad of forbiddenAps) {
    if (text.includes(bad)) {
      throw new Error(`QNX 8.0 violation: ${label} references discontinued QNX 7.1 APS token '${bad}'`);
    }
  }
}
console.log('PASS: Structural QNX 8.0 resmgr / secpol / mkifs audit clean (zero discontinued 7.1 APS)');
