# Switching-level Simulink model (MATLAB R2020b)

Layer-2 companion to the Rust host twin: a script-reproducible, programmatically
built Simulink / Simscape Electrical (SPS) model that resolves the 250 ns
power-stage grid the Rust average model cannot see. No sensorless observer, no
field weakening, no S-Function, no hand-written CubeMX artifacts.

The model, its block bodies and every parameter are text; the `.slx` is only a
compiled container. The block bodies in [`scripts/`](scripts) are injected into
the MATLAB Function blocks by the builder, so the same source feeds both the
model and [`check_controller_parity.m`](scripts/check_controller_parity.m).

## Model registry

| Item | Value |
|---|---|
| Model | [`models/sim_p0_switch_drive.slx`](models/sim_p0_switch_drive.slx) |
| Builder | [`scripts/build_switch_drive.m`](scripts/build_switch_drive.m) |
| Solver | `FixedStepDiscrete`, fixed step 250 ns (`Ts/200`), `powergui` Discrete TBE |
| Carrier | 20 kHz centre-aligned triangle, 200 power steps per PWM period |
| Deadtime | 500 ns on both edges, exactly 2 power steps |
| Current loop | 20 kHz divider inside the 250 ns block (`n == 0`), one-period ADC delay |
| Plant | 24 V source, SPS `Universal Bridge` (MOSFET/diodes), WK4310H PMSM |
| Sense | low-side shunt gating, 260 ns RC, 12 bit latch at valley + 2.5 us |
| Inputs | `iq_ref`, `id_ref`, `speed_rpm`, `S`, `offset_abc`, `sigma`, `seed`, `StopTime` |
| Outputs | 12 B `RawTraceFrame` CSV rows, per-period metrics, fast zoom arrays |
| Runtime | case 1 (0.16 s) 14.1 s; case 2 (0.08 s) 2.4 s; aux (0.10 s) 2.1 s; zoom (0.5 ms) 0.9 s |
| Last verified | 2026-12-04, R2020b 9.9.0.1467703 |

Parameter source of truth: [`params/wk4310h.json`](params/wk4310h.json), loaded
and cross-checked by [`scripts/init_params.m`](scripts/init_params.m). Values are
mirrored from `software/contracts/src/motor/config_hw.rs`,
`software/contracts/src/joint/config_budget.rs`,
`software/algorithms/src/motor/config_motor.rs`,
`software/algorithms/src/motor/config_policy.rs` and
`software/foc-fast-core/src/motor/chain_current.rs`; do not copy from old notes.

## Historical 500 ns operating point

`params/wk4310h.json`, `scripts/`, `models/sim_p0_switch_drive.slx` and both
`golden/` CSVs encode the **original 500 ns deadtime (2 × 250 ns power-step)**
switch-level study. The firmware limb now uses
[`config_hw::PWM_DEADTIME_NS`](../software/contracts/src/motor/config_hw.rs)
(200 ns per ADR-20); do **not** edit `pwm_deadtime_ns` in the JSON to match it.
`init_params.m` pins the 250 ns power grid with `deadtime_steps == 2` and
`pwm_gates_block.m` (hence the compiled `.slx`) hard-codes the two-step turn-on
delay, so a 200 ns value fails the integer-step assertion and desynchronizes
the model from its golden traces. Firmware alignment is an in-memory edit, not
a disk change: see §1.1 of
[`docs/software-architecture.md`](../docs/software-architecture.md) and
[`software/sim-replay/tests/tests.rs`](../software/sim-replay/tests/tests.rs)
(`params_disk_and_profiles`).

## Sampling sign across domains

MATLAB models the low-side shunt with a positive scalar: `sense_block.m` forms
`SOx = S_k * i_k` and latches `code = adc_mid + y / amps_per_lsb`, while
`foc_ctrl_block.m` decodes with the same positive slope. Firmware
[`chain_sense`](../software/foc-fast-core/src/motor/chain_sense.rs) and
`sim-replay` apply `SOX_CURRENT_SIGN = -1`, i.e. a negative slope: a larger
code means a more negative phase current. Cross-domain comparisons must flip
the sign explicitly; never compare raw codes or currents from the two models
without checking it.

## Reproduction

Run from the repository root; replace `<MATLAB_BIN>` with the local `matlab`
executable (no absolute path is stored in this file).

```sh
<MATLAB_BIN> -batch "addpath('simulation/scripts'); build_switch_drive"
<MATLAB_BIN> -batch "run('simulation/scripts/check_controller_parity.m')"
<MATLAB_BIN> -batch "run('simulation/scripts/run_switch_cases.m')"
<MATLAB_BIN> -batch "run('simulation/scripts/plot_switch_waveforms.m')"
```

The builder starts from `new_system`, adds every block and line, and saves the
model. `run_switch_cases.m` reloads the model per case so MATLAB Function
persistent states start clean. Plots land in `simulation/out/` (gitignored).

## Trace contract

Every golden row is `tick,code_a,code_b,code_c,flags` with LF endings, five
non-negative integers, and `flags` matching `contracts::motor::protocol_safety`:
bit 0-2 window A/B/C (`duty <= tls_cal_d_max`), bit 3 rail
(`code < 64` or `> 4032`), bit 4 reconstructed (0), bit 5 tripped (0), bit 6
frozen (0). Ticks are PWM periods from 0.

## Quantitative findings (2026-12-04)

| Metric | Case 1 (0.9 A, 200 rpm) | Case 2 (0.9 A, 400 rpm) |
|---|---|---|
| Mean `i_q` | 0.8977 A | 0.2983 A (voltage-limited) |
| Mean `i_d` | 0.0011 A | -0.0042 A |
| Phase-A `i_pp` per period | 36.2 mA | 35.2 mA |
| `i_q` ripple per period | 38.3 mA | n/a (saturated) |
| Low-side sample vs period average | 15.56 mA RMS / 34.31 mA max | n/a |
| Same, gain-normalized by `S` | 6.62 mA RMS / 15.06 mA max | n/a |
| 3-of-3 window fraction | 0.000 | 0.000 |
| 2-of-3 / 1-of-3 / invalid | 1.000 / 0.000 / 0.000 | 0.976 / 0.024 / 0.000 |
| Max high-side duty | 0.800 (deadtime-limited) | 0.7998 |
| Phase-A residual distortion | n/a | 5.7 % around the fundamental |

Controller parity: 12 000 grid points, `kp = 2.38 V/A`, `ki = 5160 V/(A*s)`,
voltage circle `8.313843876 V` at 24 V, max duty 0.799764706.

Deadtime measured from the 250 ns zoom: 500 ns (2 steps), as specified.

### TLS window collapse at the nominal point

The 200 rpm / 0.9 A point needs `R*iq + w_e*psi = 4.64 + 3.21 = 7.85 V`, i.e.
94 % of the 8.3138 V circle, before the 500 ns deadtime loss. The real deadtime
adds roughly 0.4 V of vector loss, so the peak high-side duty sits at 0.80 and no
steady period has all three phases at or below `tls_cal_d_max = 0.75`. The
nominal CSV therefore has zero steady 3-of-3 windows and the Rust TLS gate would
not accumulate a calibration window from it. This is a physical result of the
switching model, not a formatting bug: the average model has no deadtime loss
and hides the 0.75 gate margin. A dedicated feasible corner (0.20 A / 320 rpm,
`maxduty = 0.7346`) produces seven 256-sample windows and recovers the injected
relative gains `[0.97200, 1.02665, 1.00145]` against the expected
`[0.97200, 1.02683, 1.00116]`.

## Physical modelling caveats

- **Bridge devices**: `Ron = 0.06 ohm` per MOSFET (MP6540HA low/high side is
  roughly 60-100 mohm), `Lon = 0`, ideal diode `Vf = 0`. The snubber is
  `Rs = 1e9 ohm`, `Cs = inf`, i.e. a leakage path of order 24 nA, not a
  switching aid; verify with the DC bus current at zero gate before comparing
  milliamp-level ripple.
- **Low-side sensing**: the modeled `SOx` input is `S_k * i_k` while the
  low-side MOSFET conducts and 0 A otherwise (including the 500 ns deadtime);
  body-diode conduction is not sensed because the real MP6540HA shunt only
  carries low-side channel current. The 260 ns RC is the analog frontend, not
  the MP6540 internal settling; the latter is covered by the 2.5 us sample
  offset.
- **PWM quantization**: the 250 ns grid quantizes duty to 0.5 % (21 timer
  counts at ARR = 4250). Ripple and sampling-error numbers include this
  discretization; the MCU itself resolves 1/4250.
- **Machine**: WK4310H, `Rs = 5.16 ohm`, `Ld = Lq = 2.38 mH`, `psi = 0.010952 Wb`,
  `p = 14`, round rotor, sinusoidal EMF, speed input in mechanical rad/s,
  original-Park reference angle. The rotor angle reported by the block equals
  `p * wm * t` to double precision over the tested window.
- **Current loop**: PI plus cross-decoupling and BEMF feed-forward, d-axis
  priority circle clamp, back-calculation anti-windup, integer SVPWM clamped to
  `D_MAX`. No deadtime compensation: the firmware `FastLoop::step` used by the
  20 kHz task does not apply it either.
- **ADC delay**: the controller consumes the previous period's latch, matching
  the ISR order (convert at valley + 2.5 us, control at the next valley).

## Files

- [`scripts/init_params.m`](scripts/init_params.m): JSON load, derived gains,
  compile-time-equivalent assertions.
- [`scripts/foc_ctrl_step.m`](scripts/foc_ctrl_step.m): pure one-tick FOC math.
- [`scripts/foc_ctrl_block.m`](scripts/foc_ctrl_block.m): 20 kHz divider wrapper.
- [`scripts/pwm_gates_block.m`](scripts/pwm_gates_block.m): carrier, deadtime.
- [`scripts/sense_block.m`](scripts/sense_block.m): low-side shunt, RC, ADC.
- [`scripts/telemetry_block.m`](scripts/telemetry_block.m): per-period trace row.
- [`scripts/build_switch_drive.m`](scripts/build_switch_drive.m): model builder.
- [`scripts/check_controller_parity.m`](scripts/check_controller_parity.m):
  parity against the FastLoop formulas.
- [`scripts/run_switch_cases.m`](scripts/run_switch_cases.m): cases, CSVs, metrics.
- [`scripts/plot_switch_waveforms.m`](scripts/plot_switch_waveforms.m): PNG zoom plots.
- [`golden/trace_switch_nominal.csv`](golden/trace_switch_nominal.csv) and
  [`golden/trace_switch_high_mod.csv`](golden/trace_switch_high_mod.csv):
  12 B-compatible traces for Rust `sim-replay`.

Disk-backed gates:

- [`docs/software-architecture.md`](../docs/software-architecture.md) §1.1:
  the one-table landing map for new code and the historical-JSON caveat.
- [`software/sim-replay/tests/tests.rs`](../software/sim-replay/tests/tests.rs):
  host tests that re-read this directory's JSON and golden CSVs on every run,
  so parameter or trace drift fails `cargo xtask test`.
