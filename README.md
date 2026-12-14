# SteerGuardQNX 8.0

**ISO 26262 ASIL-D Deterministic Steer-by-Wire & AUTOSAR E2E Profile-1 Safety Supervisor for QNX Neutrino 8.0**

Built for the **QNX Global Hackathon 2026 — Track 2: Automotive and Mobility**.

- **Interactive Live Workbench (GitHub Pages):** https://webinstudio-plugins.github.io/steerguard-qnx8/
- **Live Demo Video (YouTube, 1080p):** https://youtu.be/x7ZRJC9SE6c
- **Devpost Submission (Track 2: Automotive & Mobility):** https://devpost.com/software/steerguardqnx-8-0
- **Repository:** https://github.com/webinstudio-plugins/steerguard-qnx8

## Workbench Screenshots

| Nominal Highway (`110 km/h`, `0x1dc11cd3`) | Rollover Envelope Clamp (`130 km/h` → `±42.0°`) |
| --- | --- |
| ![Nominal Highway](assets/01_nominal_highway_workbench.png) | ![Rollover Clamp](assets/02_rollover_envelope_clamp.png) |

| Dual Sensor Loss → `SAFE_LOCKOUT` & Clutch `ENGAGED` | C11 Zero-Heap & CI Proof (`80 ns` GCC / `0` ASan errors) |
| --- | --- |
| ![Safe Lockout](assets/03_sensor_isolation_e2e_lockout.png) | ![CI Proof](assets/04_qnx8_architecture_ci_proof.png) |

## What It Solves

Modern steer-by-wire (SbW) automotive architectures remove the continuous mechanical steering shaft between handwheel and front rack. Meeting **ISO 26262 ASIL-D** requires deterministic fault detection and fail-operational handover inside a **10 ms Fault Tolerant Time Interval (FTTI)** with zero unbounded heap allocations, strict priority isolation, and tamper-resistant bus frame authentication.

**SteerGuardQNX 8.0** implements a pure fixed-point C11 1 kHz safety supervisor coupled with a native QNX Neutrino 8.0 resource manager (`/dev/steerguard0`), `secpol` least-privilege security policy, and `mkifs` aarch64le boot image specification:

1. **Zero-Heap Fixed-Point C11 Kernel (`src/steerguard_core.c`):** Pure `int32_t` millidegree / `uint16_t` decikmh arithmetic (zero floating-point in the safety path, proven **0 dynamic heap allocations** via `-Wl,--wrap=malloc/calloc/realloc/free` across 10,000 ticks and all fault transitions).
2. **AUTOSAR E2E Profile-1 Bus Protection:** Full **SAE-J1850 CRC-8** (`poly 0x1D`, `init 0xFF`, `xorout 0xFF`) + 4-bit rolling alive counter (`0..14`) + Data ID (`0x5347`). Rejects single-bit corruption and frozen/replayed CAN-FD frames within `1 ms` (`DEGRADED_E2E_HOLD`) and escalates to `LIMP_HOME_CENTERING` on the 3rd consecutive failure (`3 ms < 10 ms` FTTI).
3. **Dual-Channel Asymmetric Voter + Kinematic Yaw Cross-Check:** Arbitrates primary (`CH-A`) and redundant (`CH-B`) angle sensors against IMU yaw-rate kinematics (`CH-C`) to isolate a stuck/drifting channel in `3 ms` (`DEGRADED_CH_A` / `DEGRADED_CH_B`) without losing steerability.
4. **Rollover-Safe Speed Envelope & Slew Limiter:** Smoothly contracts maximum commanded steering angle from `±540°` at parking (`<= 15 km/h`) to `±180°` (`60 km/h`) and hard-clamps to `±42°` at highway speeds (`>= 130 km/h`), bounded by a `450°/s` rack slew limiter (`150°/s` gentle return-to-center in limp-home, engaging the mechanical fail-safe steering column clutch at `<= 5 km/h` once centered).
5. **QNX Neutrino 8.0 Native Architecture (Zero Discontinued 7.1 APS):** Uses `SCHED_FIFO` priority bands (`63` timer pulse, `58` safety voter, `52` CAN-FD/SOME/IP gateway, `40` HMI telemetry), `PTHREAD_PRIO_INHERIT` mutexes, `secpol_transition_type()`, `procmgr_ability()`, `qnx8/steerguard.secpol`, and `qnx8/steerguard_aarch64le.build`.
6. **Tamper-Evident FNV-1a Telemetry Chain & 64/64 Bit-Exact C11 ↔ JS Parity:** Every 1 ms step hashes mode, fault bitmask, fused/actuated angles, envelope limit, and E2E CRC into a 32-bit FNV-1a chain verified identically between compiled C11 and the live browser workbench in CI.

## Verified CI Benchmarks & Parity Proof

GitHub Actions CI Run: https://github.com/webinstudio-plugins/steerguard-qnx8/actions/runs/49180388310

| Toolchain | Samples | Nominal 1 kHz Step (`p50 / p99 / p999`) | Fault Isolation Step (`p50 / p99 / p999`) | Heap Calls | 64/64 C11↔JS Hash |
| --- | ---: | ---: | ---: | ---: | --- |
| **GCC 15 (`-O3`, `-Wl,--wrap=malloc`)** | `100,000` | **`80 ns / 91 ns / 110 ns`** | **`80 ns / 91 ns / 100 ns`** | **`0`** | **`0x1dc11cd3`** |
| **Clang 21.1.8 (`ASan + UBSan`)** | `100,000` | **`240 ns / 301 ns / 401 ns`** | **`240 ns / 260 ns / 291 ns`** | **`0 errors`** | **`0x1dc11cd3`** |

## Build & Verify (Host C11 + JS Parity)

```bash
# GCC C11 Release + Linker Zero-Heap Trap
CC=gcc cmake -S . -B build-gcc -DCMAKE_BUILD_TYPE=Release -DSG_ENABLE_HEAP_WRAP=ON
cmake --build build-gcc --parallel 2
ctest --test-dir build-gcc --output-on-failure --verbose
./build-gcc/bench_and_trace benchmarks/ci_gcc_results.json benchmarks/golden_trace.json "GCC"
node scripts/verify_all.mjs benchmarks/golden_trace.json
```

## Honest Verification Scope

- **Executed & Proven in CI:** C11 safety kernel compilation (`-Wall -Wextra -Werror -Wpedantic`), 11-scenario ISO 26262 + zero-heap linker trap (`0` allocations), Clang `ASan + UBSan` (`0` errors), 100,000-sample nanosecond latency benchmark, and 64/64-tick bit-exact C11 ↔ JS parity run on Ubuntu Linux CI runners.
- **Static QNX 8.0 Target Deliverables:** `src/qnx8/steerguard_resmgr.c`, `qnx8/steerguard.secpol`, `qnx8/steerguard_aarch64le.build`, and `qnx8/Makefile` are structurally verified against QNX SDP 8.0 APIs (and verified free of discontinued QNX 7.1 APS APIs). Physical QNX target execution is not claimed.

## License

MIT License — see [LICENSE](LICENSE).
