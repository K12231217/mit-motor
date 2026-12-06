function cfg = init_params()
%INIT_PARAMS Load the WK4310H single-source parameters and derive sim constants.
%
%   cfg = init_params() reads ``params/wk4310h.json`` (values mirrored from
%   software/contracts + software/algorithms + software/foc-fast-core), derives
%   every quantity the Simulink model needs, and runs compile-time-equivalent
%   assertions.  All numbers stay in double precision; the JSON is the only
%   source of physical facts.
%
%   R2020b: uses native jsondecode, no toolbox required.

here = fileparts(mfilename('fullpath'));
sim_root = fileparts(here);
addpath(here);
cfg = struct();

% ---- 1. single-source facts ------------------------------------------------
json_path = fullfile(sim_root, 'params', 'wk4310h.json');
assert(isfile(json_path), 'missing parameter file: %s', json_path);
p = jsondecode(fileread(json_path));

required = { ...
    'isr_period_us','pwm_arr','pwm_half_period_ns','pwm_deadtime_ns', ...
    'sample_window_min_ns','d_max','tls_cal_d_max','max_volts_per_vbus', ...
    'vbus_nominal_v','vref_v','adc_full_scale_code','adc_midscale_code', ...
    'sox_volts_per_amp','sox_amps_per_lsb','frontend_tau_ns', ...
    'r_ohm','l_h','pole_pairs','kt_nm_per_a','flux_wb', ...
    'rotor_inertia_kg_m2','gear_ratio','current_bw_rad_s', ...
    'tls_window_samples','tls_rail_low_code','tls_rail_high_code', ...
    'tls_max_step_code','tls_pe_ratio_min','tls_pe_lam1_min_a2', ...
    'tls_pe_lam3_ratio_max','tls_gain_min','tls_gain_max', ...
    'tls_max_rate_per_s','tls_max_jump_gain','tls_max_cumulative_drift', ...
    'tls_consistent_windows','tls_consistent_diff_max', ...
    'tls_holdout_reduction_min','tls_rho_fault_max','tls_residual_fault_a'};
for k = 1:numel(required)
    assert(isfield(p, required{k}), 'wk4310h.json missing key %s', required{k});
end

cfg.json = p;
cfg.scripts_dir = here;
cfg.sim_root = sim_root;
cfg.model_dir = fullfile(sim_root, 'models');
cfg.golden_dir = fullfile(sim_root, 'golden');
cfg.out_dir = fullfile(sim_root, 'out');

% ---- 2. derived quantities -------------------------------------------------
cfg.Ts = p.isr_period_us * 1e-6;                 % current-loop period, s
cfg.f_isr = 1.0 / cfg.Ts;                        % 20 kHz
cfg.pwm_half_period_s = p.pwm_half_period_ns * 1e-9;
cfg.T_pwm = 2.0 * cfg.pwm_half_period_s;         % 50 us
cfg.T_power = 250e-9;                            % power-stage step = Ts/200
cfg.n_pwm = round(cfg.Ts / cfg.T_power);         % 200 samples per PWM period
cfg.deadtime_steps = round(p.pwm_deadtime_ns * 1e-9 / cfg.T_power);
cfg.deadtime_s = p.pwm_deadtime_ns * 1e-9;
cfg.sample_delay_s = 2.5e-6;                     % valley + 2.5 us (mid of 5 us window)
cfg.n_sample = round(cfg.sample_delay_s / cfg.T_power);
cfg.rc_alpha = 1.0 - exp(-cfg.T_power / (p.frontend_tau_ns * 1e-9));

cfg.kp = p.l_h * p.current_bw_rad_s;             % V/A
cfg.ki = p.r_ohm * p.current_bw_rad_s;           % V/(A*s)
cfg.Vmax_lin = p.max_volts_per_vbus * p.vbus_nominal_v;  % 8.3138 V @ 24 V
cfg.max_duty_count = fix(p.pwm_arr * p.d_max);   % 3400 of 4250
cfg.w_e_per_mech_rpm = 2.0 * pi / 60.0 * p.pole_pairs;
cfg.tls_window_dt_s = p.tls_window_samples * cfg.Ts;

% ---- 3. compile-time-equivalent assertions --------------------------------
assert(cfg.n_pwm * cfg.T_power == cfg.Ts, 'T_power must divide Ts exactly');
assert(cfg.n_pwm == 200, 'power stage must run at 250 ns (Ts/200)');
assert(cfg.deadtime_steps == 2, '500 ns deadtime must be 2 power steps');
assert(abs(cfg.T_pwm - cfg.Ts) < 1e-15, '20 kHz carrier period must equal Ts');
assert(p.pwm_half_period_ns * 2 == p.isr_period_us * 1000, ...
    'half period * 2 must equal ISR period');
assert(p.pwm_half_period_ns * (1 - p.d_max) >= p.sample_window_min_ns - 1e-9, ...
    'low-side window below d_max must still hold sample_window_min_ns');
assert(p.pwm_deadtime_ns >= 200 && p.pwm_deadtime_ns <= 500, ...
    'deadtime outside the 200..500 ns device window');
assert(p.tls_cal_d_max < p.d_max, 'TLS calibration duty gate must be below D_MAX');
assert(abs(p.adc_midscale_code * 2 - p.adc_full_scale_code) < 1e-9, ...
    'midscale must be half of full scale');
assert(abs((2.0 * p.d_max - 1.0) / sqrt(3.0) - p.max_volts_per_vbus) < 1e-7, ...
    'max_volts_per_vbus must equal (2*D_MAX-1)/sqrt(3)');
assert(abs(p.vref_v / p.adc_full_scale_code / p.sox_volts_per_amp ...
    - p.sox_amps_per_lsb) < 1e-12, 'SOx amps/LSB must derive from VREF and V/A');
assert(abs(p.kt_nm_per_a / (1.5 * p.pole_pairs) - p.flux_wb) < 1e-12, ...
    'flux must derive from Kt and pole pairs');
assert(abs((1.0/9200.0) * 2495.0 - p.sox_volts_per_amp) < 1e-6, ...
    'SOx V/A must match the 4.99k/4.99k divider and 1/9200 ratio');
assert(cfg.max_duty_count == 3400, 'D_MAX count must be 3400/4250');
assert(cfg.n_sample > cfg.deadtime_steps, ...
    'ADC sample must happen after the low-side turn-on deadtime');
assert(cfg.rc_alpha > 0.5 && cfg.rc_alpha < 0.75, ...
    '260 ns RC at 250 ns step must give alpha in (0.5, 0.75)');
assert(p.tls_rail_low_code < p.tls_rail_high_code && p.tls_rail_high_code < 4095, ...
    'TLS rail codes out of range');
assert(p.tls_gain_min < 1.0 && p.tls_gain_max > 1.0, ...
    'TLS gain box must contain unity');
assert(p.tls_consistent_windows >= 2, 'consistency needs at least 2 windows');
assert(p.tls_consistent_diff_max > 0 && p.tls_holdout_reduction_min > 1.0, ...
    'consistency thresholds must be positive');
end
