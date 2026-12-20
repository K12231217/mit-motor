function P = params_wk4310h()
%PARAMS_WK4310H Verified WK4310H motor, inverter, timing, and scheme parameters.
% All hardware & firmware constants verified against mit-motor source code by
% verify_inputs.py (config_motor.rs, config_hw.rs, config_budget.rs,
% config_policy.rs, chain_pid.rs, chain_current.rs).

    % --- Motor nameplate & electrical parameters (config_motor.rs) ---
    P.R_pp          = 10.32;                     % Line-to-line resistance [Ohm]
    P.L_pp          = 4.76e-3;                   % Line-to-line inductance [H]
    P.R             = P.R_pp / 2.0;              % Phase resistance [Ohm] = 5.16
    P.L             = P.L_pp / 2.0;              % Phase inductance [H]   = 2.38e-3
    P.Ld            = P.L;
    P.Lq            = P.L;
    P.pole_pairs    = 14;
    P.Kt            = 0.23;                      % Torque constant [N*m/A]
    P.Kv_rpm_per_v  = 43.0;
    P.flux          = P.Kt / (1.5 * P.pole_pairs); % PM flux linkage [Wb] = 0.010952381
    P.Vbus          = 24.0;                      % Nominal DC bus [V]
    P.I_nom         = 0.9;                       % Rated current [A]
    P.I_stall       = 1.9;                       % Stall current [A]
    P.J             = 161.0e-7;                  % Rotor inertia [kg*m^2] = 1.61e-5
    P.rpm_nom       = 504.0;                     % Rated speed [rpm]
    P.rpm_max       = 1028.0;                    % Max speed [rpm]
    P.omega_e_nom   = P.rpm_nom * 2*pi/60 * P.pole_pairs; % 738.9026 rad/s
    P.omega_e_mid   = 250.0   * 2*pi/60 * P.pole_pairs;   % 366.5191 rad/s
    P.bemf_nom      = P.omega_e_nom * P.flux;             % 8.0927 V

    % --- Hardware, PWM, ADC & Timing (config_hw.rs, config_budget.rs) ---
    P.fs            = 20000.0;                   % Current loop & PWM freq [Hz]
    P.Ts            = 1.0 / P.fs;                % 50 us
    P.PWM_ARR       = 4250;
    P.D_max         = 0.80;                      % Max high-side duty (low-side 5us window)
    P.deadtime_s    = 200e-9;                    % Hardware TIM1 deadtime [s]
    P.V_max         = (2.0 * P.D_max - 1.0) / sqrt(3.0) * P.Vbus; % 8.31384388 V
    P.V_dt_phase    = (P.deadtime_s / P.Ts) * P.Vbus;             % 0.096 V/phase
    P.V_dt_dq       = (4.0 / pi) * P.V_dt_phase;                  % 0.12223 V fundamental dq
    P.i_dt_smooth   = 0.015;                     % Smooth sign transition [A] (sim-replay)

    P.Vref          = 2.5;
    P.ADC_FS        = 4096.0;
    P.SOX_ratio     = 1.0 / 9200.0;
    P.SOX_load      = 2495.0;
    P.SOX_V_per_A   = P.SOX_ratio * P.SOX_load;
    P.SOX_A_per_LSB = P.Vref / P.ADC_FS / P.SOX_V_per_A; % 2.250595 mA/LSB
    P.adc_sigma_A   = 0.003;                     % Default ADC noise sigma [A] (sim-replay)
    P.f_lpf_yh      = 1500.0;                    % YHorizon feedback LPF cutoff [Hz]
    P.alpha_lpf_yh  = 1.0 - exp(-2*pi*P.f_lpf_yh*P.Ts);  % 0.37577

    % --- Discrete plant pole (exact ZOH) ---
    P.a_pole        = exp(-P.R * P.Ts / P.L);    % 0.8972656
    P.kp_exact_ratio = (P.R * P.Ts / P.L) * P.a_pole / (1.0 - P.a_pole); % 0.946736

    % --- Baseline firmware policy (config_policy.rs) ---
    P.bw_baseline_rad_s = 1000.0;

    % --- Scheme definitions S0-S6 ---
    % Note: S2 (1.5Ts PM>=60 & OS<5%) and S5 (1.0Ts Early-PWM PM>=60 & OS<5%)
    % target frequencies are initialized here and refined analytically in
    % run_bandwidth_study.m via exact discrete sweep.
    P.schemes = build_scheme_table(P);
end

function S = build_scheme_table(P)
    % Helper to construct a uniform scheme struct
    mk = @(id, name, wc, kp, ki, delay_half_ticks, lpf_en, dec_en, bemf_en, cvcr_en, exact_pzc, note) struct( ...
        'id', id, ...
        'name', name, ...
        'wc_rad_s', wc, ...
        'fc_hz', wc / (2*pi), ...
        'Kp', kp, ...
        'Ki', ki, ...
        'delay_half_ticks', delay_half_ticks, ... % 2 -> 1.5Ts total (OCPE), 1 -> 1.0Ts total (Early-PWM)
        'Td_tot_Ts', 0.5 * delay_half_ticks + 0.5, ...
        'lpf_en', lpf_en, ...
        'dec_en', dec_en, ...
        'bemf_en', bemf_en, ...
        'cvcr_en', cvcr_en, ...
        'exact_pzc', exact_pzc, ...
        'note', note ...
    );

    wc_s0  = P.bw_baseline_rad_s;         % 1000 rad/s (159.15 Hz)
    wc_s1a = 2*pi*350.0;                  % 2199.11 rad/s (350 Hz)
    wc_s1b = 2*pi*425.0;                  % 2670.35 rad/s (425 Hz)
    wc_s2r = 2*pi*600.0;                  % 3769.91 rad/s (600 Hz, Kp=8.97 < Vmax/0.9=9.24)
    wc_s2  = 2*pi*540.0;                  % placeholder, refined by exact sweep in run_bandwidth_study
    wc_s3a = 1.0 / (2.0 * 1.5 * P.Ts);    % 6666.67 rad/s (1061.03 Hz) TN109 1.5Ts
    wc_s3b = 1.0 / (2.0 * 1.0 * P.Ts);    % 10000.0 rad/s (1591.55 Hz) TN109 1.0Ts
    wc_s5  = 2*pi*800.0;                  % placeholder, refined by exact sweep in run_bandwidth_study

    S = [ ...
        mk('S0',        'Baseline 1000 rad/s (159 Hz)',        wc_s0,  P.L*wc_s0,  P.R*wc_s0,  2, 0, 1, 1, 0, 0, 'Current firmware config_policy.rs'), ...
        mk('S1a',       'YHorizon 350 Hz (1.5Ts, no LPF)',     wc_s1a, P.L*wc_s1a, P.R*wc_s1a, 2, 0, 1, 1, 0, 0, 'YHorizon valley-only default without LPF'), ...
        mk('S1b',       'YHorizon 425 Hz (1.5Ts, no LPF)',     wc_s1b, P.L*wc_s1b, P.R*wc_s1b, 2, 0, 1, 1, 0, 0, 'YHorizon 425 Hz on current 1.5Ts hardware'), ...
        mk('S1b_LPF',   'YHorizon 425 Hz + 1.5kHz LPF',        wc_s1b, P.L*wc_s1b, P.R*wc_s1b, 2, 1, 0, 0, 0, 0, 'YHorizon 425 Hz with 1.5kHz feedback LPF (no decouple)'), ...
        mk('S2_600',    'Param-Only Sweet Spot (600 Hz, 1.5Ts)', wc_s2r, P.L*wc_s2r, P.R*wc_s2r, 2, 0, 1, 1, 0, 0, 'Unmodified FW optimum: Kp<Vmax/0.9 avoids negative back-calc dip'), ...
        mk('S2',        'Linear Opt (1.5Ts, PM>=60 & OS<5%)',  wc_s2,  P.L*wc_s2,  P.R*wc_s2,  2, 0, 1, 1, 0, 0, 'Exact sweep opt for PM>=60 deg & OS<5% on 1.5Ts'), ...
        mk('S3a',       'TN109 MO 1.5Ts (1061 Hz)',            wc_s3a, P.L*wc_s3a, P.R*wc_s3a, 2, 0, 1, 1, 0, 0, 'Thesis proposal conservative MO on 1.5Ts'), ...
        mk('S3b_15Ts',  'TN109 MO 1.0Ts on 1.5Ts HW [RISK]',   wc_s3b, P.L*wc_s3b, P.R*wc_s3b, 2, 0, 1, 1, 0, 0, '1.0Ts MO gains running on 1.5Ts OCPE HW'), ...
        mk('S3b_10Ts',  'TN109 MO 1.0Ts on Early-PWM 1.0Ts',   wc_s3b, P.L*wc_s3b, P.R*wc_s3b, 1, 0, 1, 1, 0, 0, '1.0Ts MO gains with Early-PWM 0.5Ts update'), ...
        mk('S4_S2',     'Exact Discrete PZC @ S2',             wc_s2,  P.L*wc_s2*P.kp_exact_ratio,  P.R*wc_s2,  2, 0, 1, 1, 0, 1, 'z_c = exp(-R*Ts/L) at S2 wc'), ...
        mk('S4_S3a',    'Exact Discrete PZC @ S3a',            wc_s3a, P.L*wc_s3a*P.kp_exact_ratio, P.R*wc_s3a, 2, 0, 1, 1, 0, 1, 'z_c = exp(-R*Ts/L) at S3a wc'), ...
        mk('S5',        'Early-PWM Opt (1.0Ts, PM>=60)',       wc_s5,  P.L*wc_s5,  P.R*wc_s5,  1, 0, 1, 1, 0, 0, 'Exact sweep opt for PM>=60 deg & OS<5% with Early-PWM'), ...
        mk('S6_CVCR',   'CVCR @ S2 (Theory Extension)',        wc_s2,  P.L*wc_s2,  P.R*wc_s2,  2, 0, 0, 1, 1, 0, 'Complex Vector Current Regulator (theoretical extension, not in docs/ref)') ...
    ];
end
