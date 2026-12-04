%CHECK_CONTROLLER_PARITY Standalone parity checks for the 20 kHz FOC tick.
%
%   Runs the exact function embedded in the MATLAB Function block against the
%   FastLoop formulas from software/foc-fast-core.  No Simulink needed.
%
%   Checks:
%     1. kp = L*BW = 2.38 V/A, ki = R*BW = 5160 V/(A*s) are the derived gains.
%     2. One analytical unsaturated PI step matches kp*e + ki*e*dt to < 1e-6 V.
%     3. The d-axis-priority circle clamp equals max_volts_per_vbus*24 to < 1e-5 V.
%     4. SVPWM duty never exceeds D_MAX = 0.80 on a deterministic grid.

sim_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(sim_root, 'scripts'));
cfg = init_params();
p = cfg.json;

% ---- 1. gains --------------------------------------------------------------
kp = p.l_h * p.current_bw_rad_s;
ki = p.r_ohm * p.current_bw_rad_s;
assert(abs(cfg.kp - 2.38) < 1e-12, 'kp must be 2.38 V/A');
assert(abs(cfg.ki - 5160.0) < 1e-9, 'ki must be 5160 V/(A*s)');
assert(abs(kp - cfg.kp) < 1e-15 && abs(ki - cfg.ki) < 1e-15);

% ---- 2. analytical unsaturated step ---------------------------------------
dt = cfg.Ts;
[out, integ] = foc_ctrl_step([0 0 0], 0.0, 0.0, p.vbus_nominal_v, ...
    0.0, 0.9, [0 0], cfg.kp, cfg.ki, p.l_h, p.l_h, p.flux_wb, ...
    p.max_volts_per_vbus, p.pwm_arr, p.d_max, dt);
vq_expected = cfg.kp * 0.9 + cfg.ki * 0.9 * dt;
assert(abs(out(5) - 0.0) < 1e-12, 'i_q must be zero with zero current');
assert(abs(out(4) - 0.0) < 1e-12, 'i_d must be zero with zero current');
assert(abs(out(7) - vq_expected) < 1e-6, 'single-step v_q mismatch');
assert(abs(out(6)) < 1e-12, 'single-step v_d must stay zero');
assert(abs(integ(2) - cfg.ki * 0.9 * dt) < 1e-9, 'integrator back-calculation');

% ---- 3. voltage circle at 24 V -------------------------------------------
[out_sat, ~] = foc_ctrl_step([0 0 0], 0.0, 0.0, p.vbus_nominal_v, ...
    0.0, 1.0e3, [0 0], cfg.kp, cfg.ki, p.l_h, p.l_h, p.flux_wb, ...
    p.max_volts_per_vbus, p.pwm_arr, p.d_max, dt);
vmax_expected = (2.0 * p.d_max - 1.0) / sqrt(3.0) * p.vbus_nominal_v;
assert(abs(out_sat(7) - vmax_expected) < 1e-5, 'v_q clamp != 8.3138 V');
assert(abs(hypot(out_sat(6), out_sat(7)) - vmax_expected) < 1e-5, ...
    'voltage vector magnitude != circle radius');

% d-axis priority: both demands large -> v_d takes the full circle, v_q -> 0.
[out_d, ~] = foc_ctrl_step([0 0 0], 0.0, 0.0, p.vbus_nominal_v, ...
    1.0e3, 1.0e3, [0 0], cfg.kp, cfg.ki, p.l_h, p.l_h, p.flux_wb, ...
    p.max_volts_per_vbus, p.pwm_arr, p.d_max, dt);
assert(abs(out_d(6) - vmax_expected) < 1e-5, 'd axis must win the circle');
assert(abs(out_d(7)) < 1e-9, 'v_q must collapse to zero when v_d saturates');

% ---- 4. deterministic duty grid ------------------------------------------
curr = [-2.0 -0.5 0.0 0.5 2.0];
thetas = (0:7) * (pi / 4);
omegas = [-400.0 0.0 400.0];
refs = [-1.2 0.0 0.9 1.5];

max_duty = 0.0;
checked = 0;
for a = curr
    for b = curr
        for c = curr
            for th = thetas
                for wm = omegas
                    for iq_ref = refs
                        [o, ~] = foc_ctrl_step([a b c], th, wm, ...
                            p.vbus_nominal_v, 0.0, iq_ref, [0 0], ...
                            cfg.kp, cfg.ki, p.l_h, p.l_h, p.flux_wb, ...
                            p.max_volts_per_vbus, p.pwm_arr, p.d_max, dt);
                        d = o(1:3);
                        assert(all(d >= -1e-12) && all(d <= p.d_max + 1e-12), ...
                            'duty out of [0, D_MAX]');
                        % Integer firmware resolution: counts/ARR.
                        counts = d * p.pwm_arr;
                        assert(max(abs(counts - round(counts))) < 1e-9, ...
                            'duty is not an integer timer count');
                        max_duty = max(max_duty, max(d));
                        checked = checked + 1;
                    end
                end
            end
        end
    end
end
assert(max_duty <= p.d_max + 1e-12);

% ---- 5. park/clarke parity on a non-trivial point ------------------------
ia = 0.4; ib = -0.15; ic = -0.25;
th = 0.7;
i_alpha = ia;
i_beta = (ia + 2.0 * ib) / sqrt(3.0);
id_want = cos(th) * i_alpha + sin(th) * i_beta;
iq_want = cos(th) * i_beta - sin(th) * i_alpha;
[o, ~] = foc_ctrl_step([ia ib ic], th, 0.0, p.vbus_nominal_v, ...
    0.0, 0.0, [0 0], cfg.kp, cfg.ki, p.l_h, p.l_h, p.flux_wb, ...
    p.max_volts_per_vbus, p.pwm_arr, p.d_max, dt);
assert(abs(o(4) - id_want) < 1e-12 && abs(o(5) - iq_want) < 1e-12, ...
    'Park transform mismatch');

fprintf('PARITY PASS: %d grid points, kp=%.6f ki=%.3f, Vmax=%.9f V, max_duty=%.9f\n', ...
    checked, cfg.kp, cfg.ki, vmax_expected, max_duty);
