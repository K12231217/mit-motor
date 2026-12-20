function results = run_bandwidth_study()
%RUN_BANDWIDTH_STUDY Full frequency-domain + Simulink nonlinear study for
% mit-motor (WK4310H, STM32G474RB, 20 kHz, D_max=0.80).
%
% Keeps Simulink model and all 4 figures visible on MATLAB R2020b Desktop,
% exports high-DPI PNGs, and writes metrics_summary.json.

    out_dir = fileparts(mfilename('fullpath'));
    cd(out_dir);
    P = params_wk4310h();

    % Rebuild & open clean visual Simulink model
    build_current_loop_model(out_dir);
    model = 'wk4310h_current_loop';

    % Close any stale study figures before creating the 4 visible ones
    for fid = 101:104
        if ishandle(fid), close(fid); end
    end

    % =====================================================================
    % EXPERIMENT 1: Full-band PZC PI Sweep (1.5Ts vs 1.0Ts Early-PWM)
    % =====================================================================
    fprintf('\n=== Experiment 1: Discrete Bandwidth & Stability Sweep ===\n');
    wc_grid = linspace(500, 12000, 116); % rad/s (step 100 rad/s)
    sweep_15 = run_wc_sweep(P, wc_grid, 2); % 1.5Ts current OCPE
    sweep_10 = run_wc_sweep(P, wc_grid, 1); % 1.0Ts Early-PWM

    % Refine S2 (1.5Ts) and S5 (1.0Ts) optima: max wc with PM >= 60 deg & linear OS < 5%
    [wc_s2_opt, ~] = find_optimum_wc(P, 2, 60.0, 5.0);
    [wc_s5_opt, ~] = find_optimum_wc(P, 1, 60.0, 5.0);
    fprintf('Refined S2 (1.5Ts, PM>=60 & OS<5%%): wc = %.1f rad/s (%.1f Hz), Kp = %.4f, Ki = %.1f\n', ...
        wc_s2_opt, wc_s2_opt/(2*pi), P.L*wc_s2_opt, P.R*wc_s2_opt);
    fprintf('Refined S5 (1.0Ts, PM>=60 & OS<5%%): wc = %.1f rad/s (%.1f Hz), Kp = %.4f, Ki = %.1f\n', ...
        wc_s5_opt, wc_s5_opt/(2*pi), P.L*wc_s5_opt, P.R*wc_s5_opt);

    % Update S2, S4_S2, S5, S6_CVCR in scheme table with refined optimal wc
    S = P.schemes;
    for k = 1:numel(S)
        switch S(k).id
            case 'S2'
                S(k).wc_rad_s = wc_s2_opt;
                S(k).fc_hz    = wc_s2_opt / (2*pi);
                S(k).Kp       = P.L * wc_s2_opt;
                S(k).Ki       = P.R * wc_s2_opt;
            case 'S4_S2'
                S(k).wc_rad_s = wc_s2_opt;
                S(k).fc_hz    = wc_s2_opt / (2*pi);
                S(k).Kp       = P.L * wc_s2_opt * P.kp_exact_ratio;
                S(k).Ki       = P.R * wc_s2_opt;
            case 'S5'
                S(k).wc_rad_s = wc_s5_opt;
                S(k).fc_hz    = wc_s5_opt / (2*pi);
                S(k).Kp       = P.L * wc_s5_opt;
                S(k).Ki       = P.R * wc_s5_opt;
            case 'S6_CVCR'
                S(k).wc_rad_s = wc_s2_opt;
                S(k).fc_hz    = wc_s2_opt / (2*pi);
                S(k).Kp       = P.L * wc_s2_opt;
                S(k).Ki       = P.R * wc_s2_opt;
        end
    end

    % Evaluate exact discrete frequency-domain & linear step metrics for every scheme
    scheme_metrics = struct([]);
    for k = 1:numel(S)
        m = eval_discrete_metrics(P, S(k).Kp, S(k).Ki, S(k).delay_half_ticks, S(k).lpf_en, P.R, P.L);
        rec = S(k);
        rec.f_bw_hz      = m.f_bw_hz;
        rec.Mp_dB        = m.Mp_dB;
        rec.PM_deg       = m.PM_deg;
        rec.GM_dB        = m.GM_dB;
        rec.f_cp_hz      = m.f_cp_hz;
        rec.f_cg_hz      = m.f_cg_hz;
        rec.lin_tr_ms    = m.tr_ms;
        rec.lin_os_pct   = m.os_pct;
        rec.lin_ts2_ms   = m.ts2_ms;
        rec.noise_amp_i  = m.noise_amp_i;
        rec.noise_amp_v  = m.noise_amp_v;
        rec.stable       = m.stable;
        if isempty(scheme_metrics)
            scheme_metrics = rec;
        else
            scheme_metrics(k) = rec;
        end
        fprintf('  %-9s | fc=%6.1f Hz | Kp=%6.3f Ki=%7.1f | f_bw=%6.1f Hz | PM=%5.1f deg | GM=%5.2f dB | linOS=%5.2f%% | Nv=%5.2f V/A\n', ...
            rec.id, rec.fc_hz, rec.Kp, rec.Ki, rec.f_bw_hz, rec.PM_deg, rec.GM_dB, rec.lin_os_pct, rec.noise_amp_v);
    end

    % Cross-check discrete TF against Simulink linearize() on S0 and S2
    lin_check = struct();
    for check_id = {'S0', 'S2'}
        cid = check_id{1};
        sc = get_scheme(scheme_metrics, cid);
        configure_simulink_scheme(P, sc, 0.0, 0.0, 0.0, 0.0, 1.0, P.R, P.L);
        io(1) = linio([model '/Ref_Generator'], 2, 'input');
        io(2) = linio([model '/PMSM_dq_Plant'], 2, 'output');
        sys_lin = linearize(model, io);
        % Evaluate closed-loop -3dB BW of linearized Simulink model
        f_chk = logspace(1, log10(P.fs/2 * 0.99), 4000);
        mag_lin = squeeze(abs(freqresp(sys_lin, 2*pi*f_chk)));
        mag_lin = mag_lin / mag_lin(1);
        idx3 = find(mag_lin <= 10^(-3/20), 1, 'first');
        fbw_lin = f_chk(idx3);
        lin_check.(cid) = struct('tf_f_bw_hz', sc.f_bw_hz, 'simulink_lin_f_bw_hz', fbw_lin, ...
            'rel_diff_pct', 100*abs(fbw_lin - sc.f_bw_hz)/sc.f_bw_hz);
        fprintf('  [linearize check] %s: exact TF f_bw=%.2f Hz vs Simulink linearize=%.2f Hz (diff=%.3f%%)\n', ...
            cid, sc.f_bw_hz, fbw_lin, lin_check.(cid).rel_diff_pct);
    end

    % =====================================================================
    % EXPERIMENT 2: Simulink Nonlinear Closed-Loop Step Comparison
    % =====================================================================
    fprintf('\n=== Experiment 2: Simulink Nonlinear Step Comparison (0->0.9 A & 0->0.1 A) ===\n');
    step_ids = {'S0', 'S1a', 'S1b', 'S1b_LPF', 'S2_600', 'S2', 'S3a', 'S3b_15Ts', 'S3b_10Ts', 'S4_S2', 'S4_S3a', 'S5'};
    sim_step_rated = struct();
    sim_step_small = struct();

    for k = 1:numel(step_ids)
        sid = step_ids{k};
        sc = get_scheme(scheme_metrics, sid);
        idx_sc = find(strcmp({scheme_metrics.id}, sid), 1);

        % Rated step: 0 -> 0.9 A at t = 0.5 ms
        [t_r, log_r] = run_sim_case(model, P, sc, 0.9, 0.0005, 0.0, 0.01, 0.0065, 0.0, 0, 0, 0, 1, P.R, P.L);
        m_r = compute_step_metrics(t_r, log_r(:,4), log_r(:,8), 0.0005, 0.9);
        sim_step_rated.(sid) = struct('t_ms', (t_r - 0.0005)*1e3, 'iq', log_r(:,4), 'vq', log_r(:,8), 'metrics', m_r);

        % Small-signal step: 0 -> 0.1 A at t = 0.5 ms (unsaturated for all schemes)
        [t_s, log_s] = run_sim_case(model, P, sc, 0.1, 0.0005, 0.0, 0.01, 0.0065, 0.0, 0, 0, 0, 1, P.R, P.L);
        m_s = compute_step_metrics(t_s, log_s(:,4), log_s(:,8), 0.0005, 0.1);
        sim_step_small.(sid) = struct('t_ms', (t_s - 0.0005)*1e3, 'iq', log_s(:,4), 'vq', log_s(:,8), 'metrics', m_s);

        % Store into scheme_metrics
        scheme_metrics(idx_sc).sim_rated_tr_ms  = m_r.tr_ms;
        scheme_metrics(idx_sc).sim_rated_os_pct = m_r.os_pct;
        scheme_metrics(idx_sc).sim_rated_ts2_ms = m_r.ts2_ms;
        scheme_metrics(idx_sc).sim_rated_vq_max = m_r.vq_peak;
        scheme_metrics(idx_sc).sim_rated_sse_mA = m_r.sse_mA;
        scheme_metrics(idx_sc).sim_small_tr_ms  = m_s.tr_ms;
        scheme_metrics(idx_sc).sim_small_os_pct = m_s.os_pct;
        scheme_metrics(idx_sc).sim_small_ts2_ms = m_s.ts2_ms;

        fprintf('  %-9s | Rated 0.9A: tr=%5.3f ms, OS=%5.2f%%, ts2=%5.3f ms, vq_pk=%5.2f V | Small 0.1A: tr=%5.3f ms, OS=%5.2f%%\n', ...
            sid, m_r.tr_ms, m_r.os_pct, m_r.ts2_ms, m_r.vq_peak, m_s.tr_ms, m_s.os_pct);
    end

    % =====================================================================
    % EXPERIMENT 3: High-Speed Cross-Coupling & Voltage Circle Saturation
    % =====================================================================
    fprintf('\n=== Experiment 3: High-Speed Cross-Coupling (250 rpm) & Saturation (504 rpm) ===\n');
    sc_s2   = get_scheme(scheme_metrics, 'S2');
    sc_cvcr = get_scheme(scheme_metrics, 'S6_CVCR');

    % --- Case 3A: 250 rpm (omega_e = 366.5 rad/s, BEMF = 4.01 V), iq step 0 -> 0.9 A ---
    sc_nodec = sc_s2; sc_nodec.dec_en = 0; sc_nodec.bemf_en = 0; sc_nodec.cvcr_en = 0;
    [t3a, log_3a_nodec]  = run_sim_case(model, P, sc_nodec, 0.9, 0.001, 0.0, 0.01, 0.006, P.omega_e_mid, 0, 0, 0, 1, P.R, P.L);
    [~,   log_3a_dec]    = run_sim_case(model, P, sc_s2,    0.9, 0.001, 0.0, 0.01, 0.006, P.omega_e_mid, 0, 0, 0, 1, P.R, P.L);
    [~,   log_3a_cvcr]   = run_sim_case(model, P, sc_cvcr,  0.9, 0.001, 0.0, 0.01, 0.006, P.omega_e_mid, 0, 0, 0, 1, P.R, P.L);
    % Inductance +25% mismatch sensitivity at 250 rpm
    [~,   log_3a_dec_L]  = run_sim_case(model, P, sc_s2,    0.9, 0.001, 0.0, 0.01, 0.006, P.omega_e_mid, 0, 0, 0, 1, P.R, 1.25*P.L);
    [~,   log_3a_cvcr_L] = run_sim_case(model, P, sc_cvcr,  0.9, 0.001, 0.0, 0.01, 0.006, P.omega_e_mid, 0, 0, 0, 1, P.R, 1.25*P.L);

    idx_post3a = t3a >= 0.001;
    exp3a = struct( ...
        'rpm', 250.0, 'omega_e', P.omega_e_mid, 'bemf_V', P.omega_e_mid * P.flux, ...
        'nodec_id_peak_mA',  max(abs(log_3a_nodec(idx_post3a, 3)))*1e3, ...
        'dec_id_peak_mA',    max(abs(log_3a_dec(idx_post3a, 3)))*1e3, ...
        'cvcr_id_peak_mA',   max(abs(log_3a_cvcr(idx_post3a, 3)))*1e3, ...
        'dec_L125_id_peak_mA',  max(abs(log_3a_dec_L(idx_post3a, 3)))*1e3, ...
        'cvcr_L125_id_peak_mA', max(abs(log_3a_cvcr_L(idx_post3a, 3)))*1e3 ...
    );
    fprintf('  [250 rpm] |id| spike: NoDec=%.1f mA | FW Dec+BEMF=%.1f mA (L+25%%: %.1f mA) | CVCR=%.1f mA (L+25%%: %.1f mA)\n', ...
        exp3a.nodec_id_peak_mA, exp3a.dec_id_peak_mA, exp3a.dec_L125_id_peak_mA, exp3a.cvcr_id_peak_mA, exp3a.cvcr_L125_id_peak_mA);

    % --- Case 3B: 504 rpm (omega_e = 738.9 rad/s, BEMF = 8.093 V vs Vmax = 8.314 V) ---
    % Pulse 0 -> 0.9 A at 1.0 ms (heavily saturates Vq=8.314 V), then 0.9 -> 0 A at 5.0 ms
    [t3b, log_3b_aw]     = run_sim_case(model, P, sc_s2,    0.9, 0.001, -0.9, 0.005, 0.009, P.omega_e_nom, 0, 0, 0, 1, P.R, P.L);
    [~,   log_3b_noaw]   = run_sim_case(model, P, sc_s2,    0.9, 0.001, -0.9, 0.005, 0.009, P.omega_e_nom, 0, 0, 0, 0, P.R, P.L);
    [~,   log_3b_nodec]  = run_sim_case(model, P, sc_nodec, 0.9, 0.001, -0.9, 0.005, 0.009, P.omega_e_nom, 0, 0, 0, 1, P.R, P.L);
    [~,   log_3b_cvcr]   = run_sim_case(model, P, sc_cvcr,  0.9, 0.001, -0.9, 0.005, 0.009, P.omega_e_nom, 0, 0, 0, 1, P.R, P.L);

    % Quantify 504 rpm saturation plateau & release recovery time (return within +/- 20 mA of 0 A after t=5.0 ms)
    idx_sat = (t3b >= 0.0035) & (t3b <= 0.0049);
    iq_sat_plateau = mean(log_3b_aw(idx_sat, 4));
    rec_aw_ms    = recovery_time_ms(t3b, log_3b_aw(:,4),    0.005, 0.02);
    rec_noaw_ms  = recovery_time_ms(t3b, log_3b_noaw(:,4),  0.005, 0.02);
    rec_nodec_ms = recovery_time_ms(t3b, log_3b_nodec(:,4), 0.005, 0.02);
    rec_cvcr_ms  = recovery_time_ms(t3b, log_3b_cvcr(:,4),  0.005, 0.02);
    exp3b = struct( ...
        'rpm', 504.0, 'omega_e', P.omega_e_nom, 'bemf_V', P.bemf_nom, 'V_max_V', P.V_max, ...
        'voltage_headroom_V', P.V_max - P.bemf_nom, ...
        'iq_max_steady_A', (P.V_max - P.bemf_nom) / P.R, ...
        'iq_sat_plateau_A', iq_sat_plateau, ...
        'rec_aw_ms', rec_aw_ms, 'rec_noaw_ms', rec_noaw_ms, ...
        'rec_nodec_ms', rec_nodec_ms, 'rec_cvcr_ms', rec_cvcr_ms, ...
        'noaw_vq_stuck_ms', vq_stuck_time_ms(t3b, log_3b_noaw(:,8), 0.005, 0.99*P.V_max), ...
        'aw_vq_stuck_ms',   vq_stuck_time_ms(t3b, log_3b_aw(:,8),   0.005, 0.99*P.V_max) ...
    );
    fprintf('  [504 rpm] BEMF=%.3f V vs Vmax=%.3f V (headroom=%.3f V -> iq_max=%.4f A, sim=%.4f A)\n', ...
        exp3b.bemf_V, exp3b.V_max_V, exp3b.voltage_headroom_V, exp3b.iq_max_steady_A, exp3b.iq_sat_plateau_A);
    fprintf('  [504 rpm] Desat recovery: BackCalc-AW=%.3f ms (vq stuck=%.3f ms) | No-AW=%.3f ms (vq stuck=%.3f ms) | NoDec=%.3f ms | CVCR=%.3f ms\n', ...
        exp3b.rec_aw_ms, exp3b.aw_vq_stuck_ms, exp3b.rec_noaw_ms, exp3b.noaw_vq_stuck_ms, exp3b.rec_nodec_ms, exp3b.rec_cvcr_ms);

    % =====================================================================
    % EXPERIMENT 4: R/L Parameter Perturbation + ADC Noise / Deadtime
    % =====================================================================
    fprintf('\n=== Experiment 4: R/L Perturbation (5x5 Grid) & Noise/Deadtime Robustness ===\n');
    R_scales = [0.85, 0.95, 1.00, 1.15, 1.35];
    L_scales = [0.75, 0.875, 1.00, 1.125, 1.25];
    sc_s3a = get_scheme(scheme_metrics, 'S3a');

    rob_s2  = run_rl_grid(model, P, sc_s2,  R_scales, L_scales);
    rob_s3a = run_rl_grid(model, P, sc_s3a, R_scales, L_scales);
    fprintf('  S2  R/L worst case: PM_min=%.2f deg, GM_min=%.2f dB, smallOS_max=%.2f%%, ratedOS_max=%.2f%%\n', ...
        rob_s2.PM_min, rob_s2.GM_min, rob_s2.small_os_max, rob_s2.rated_os_max);
    fprintf('  S3a R/L worst case: PM_min=%.2f deg, GM_min=%.2f dB, smallOS_max=%.2f%%, ratedOS_max=%.2f%%\n', ...
        rob_s3a.PM_min, rob_s3a.GM_min, rob_s3a.small_os_max, rob_s3a.rated_os_max);

    % Noise (3 mA) + Quantization (2.25 mA/LSB) + 200 ns Deadtime Simulink test
    noise_ids = {'S0', 'S1b', 'S1b_LPF', 'S2_600', 'S2', 'S3a', 'S5'};
    noise_res = struct([]);
    for k = 1:numel(noise_ids)
        nid = noise_ids{k};
        sc = get_scheme(scheme_metrics, nid);
        [tn, logn] = run_sim_case(model, P, sc, 0.5, 0.0005, 0.0, 0.02, 0.015, 0.0, 1, 1, 1, 1, P.R, P.L);
        % Steady-state window t in [7 ms, 15 ms]
        idx_ss = tn >= 0.007;
        iq_ss = logn(idx_ss, 4);
        vq_ss = logn(idx_ss, 8);
        nr = struct( ...
            'id', nid, ...
            'iq_mean_A', mean(iq_ss), ...
            'iq_rms_mA', std(iq_ss)*1e3, ...
            'vq_rms_mV', std(vq_ss)*1e3, ...
            'iq_pp_mA',  (max(iq_ss)-min(iq_ss))*1e3 ...
        );
        if isempty(noise_res), noise_res = nr; else, noise_res(k) = nr; end
        fprintf('  [Noise+Quant+200nsDT] %-8s | iq_rms=%5.3f mA | iq_pp=%6.2f mA | vq_rms=%6.2f mV\n', ...
            nr.id, nr.iq_rms_mA, nr.iq_pp_mA, nr.vq_rms_mV);
    end

    % =====================================================================
    % PLOTTING: 4 Visible High-Res Figures + PNG Export
    % =====================================================================
    plot_fig1(out_dir, P, sweep_15, sweep_10, scheme_metrics);
    plot_fig2(out_dir, P, sim_step_rated, sim_step_small, scheme_metrics);
    plot_fig3(out_dir, P, t3a, log_3a_nodec, log_3a_dec, log_3a_cvcr, log_3a_dec_L, log_3a_cvcr_L, ...
        t3b, log_3b_aw, log_3b_noaw, log_3b_nodec, log_3b_cvcr);
    plot_fig4(out_dir, P, R_scales, L_scales, rob_s2, rob_s3a, noise_res);

    % =====================================================================
    % EXPORT STRUCTURED METRICS JSON
    % =====================================================================
    results = struct();
    results.params = struct( ...
        'R_ohm', P.R, 'L_h', P.L, 'pole_pairs', P.pole_pairs, 'Kt', P.Kt, ...
        'flux_wb', P.flux, 'Vbus_V', P.Vbus, 'D_max', P.D_max, 'V_max_V', P.V_max, ...
        'fs_hz', P.fs, 'Ts_s', P.Ts, 'deadtime_s', P.deadtime_s, ...
        'sox_amps_per_lsb', P.SOX_A_per_LSB, 'adc_sigma_A', P.adc_sigma_A, ...
        'a_pole', P.a_pole, 'kp_exact_ratio', P.kp_exact_ratio ...
    );
    results.schemes = scheme_metrics;
    results.linearize_check = lin_check;
    results.exp3a_250rpm = exp3a;
    results.exp3b_504rpm = exp3b;
    results.exp4_rl_s2 = struct( ...
        'PM_min', rob_s2.PM_min, 'GM_min', rob_s2.GM_min, ...
        'small_os_max', rob_s2.small_os_max, 'rated_os_max', rob_s2.rated_os_max, ...
        'worst_RL_PM', rob_s2.worst_RL_PM ...
    );
    results.exp4_rl_s3a = struct( ...
        'PM_min', rob_s3a.PM_min, 'GM_min', rob_s3a.GM_min, ...
        'small_os_max', rob_s3a.small_os_max, 'rated_os_max', rob_s3a.rated_os_max, ...
        'worst_RL_PM', rob_s3a.worst_RL_PM ...
    );
    results.exp4_noise_deadtime = noise_res;

    json_path = fullfile(out_dir, 'metrics_summary.json');
    fid = fopen(json_path, 'w');
    fprintf(fid, '%s\n', jsonencode(results));
    fclose(fid);
    fprintf('\n[run_bandwidth_study] Wrote %s and 4 visible PNG figures.\n', json_path);

    % Leave Simulink model open & visible with S2 parameters loaded
    configure_simulink_scheme(P, sc_s2, 0.0, 0, 0, 0, 1, P.R, P.L);
    open_system(model);
end

% =========================================================================
% HELPER FUNCTIONS
% =========================================================================

function [L_tf, T_tf, Tn_tf, Su_tf] = build_discrete_tfs(P, Kp, Ki, delay_half_ticks, lpf_en, R_act, L_act)
    Ts = P.Ts;
    a = exp(-R_act * Ts / L_act);
    if delay_half_ticks == 2
        % Exact z^-1 * G_zoh(z) = (1-a) / (R * z * (z - a))
        Gp = tf([1 - a], [R_act, -R_act * a, 0], Ts);
    elseif delay_half_ticks == 1
        % Exact c2d(1/(Ls+R), Ts, 'zoh', InputDelay=0.5*Ts)
        ah = sqrt(a);
        Gp = tf([(1 - ah), ah*(1 - ah)], [R_act, -R_act * a, 0], Ts);
    else
        Gp = tf([1 - a], [R_act, -R_act * a], Ts);
    end
    % Backward Euler PI: C(z) = Kp + Ki*Ts*z/(z-1) = ((Kp+Ki*Ts)*z - Kp)/(z-1)
    C = tf([Kp + Ki*Ts, -Kp], [1, -1], Ts);
    if lpf_en
        alpha = P.alpha_lpf_yh;
        H = tf([alpha, 0], [1, -(1 - alpha)], Ts);
    else
        H = tf(1, 1, Ts);
    end
    L_tf  = minreal(C * Gp * H, 1e-12);
    T_tf  = minreal(feedback(C * Gp, H), 1e-12);
    Tn_tf = minreal(feedback(L_tf, 1), 1e-12);
    Su_tf = minreal(feedback(C * H, Gp), 1e-12);
end

function m = eval_discrete_metrics(P, Kp, Ki, delay_half_ticks, lpf_en, R_act, L_act)
    [L_tf, T_tf, Tn_tf, Su_tf] = build_discrete_tfs(P, Kp, Ki, delay_half_ticks, lpf_en, R_act, L_act);
    Ts = P.Ts;
    p = pole(T_tf);
    m.stable = all(abs(p) < 1.0 - 1e-9);

    % Margins
    [Gm, Pm, Wcg, Wcp] = margin(L_tf);
    if ~isfinite(Gm) || Gm <= 0
        m.GM_dB = -inf;
    else
        m.GM_dB = 20*log10(Gm);
    end
    m.PM_deg = Pm;
    m.f_cg_hz = Wcg / (2*pi);
    m.f_cp_hz = Wcp / (2*pi);

    % Dense frequency grid up to Nyquist for exact -3 dB BW and peaking
    f_grid = logspace(1, log10(P.fs/2 * 0.999), 6000);
    w_grid = 2*pi*f_grid;
    H_T = squeeze(freqresp(T_tf, w_grid));
    mag = abs(H_T);
    dc  = mag(1);
    mag_n = mag / dc;
    m.Mp_dB = 20*log10(max(mag_n));
    idx3 = find(mag_n <= 10^(-3/20), 1, 'first');
    if isempty(idx3)
        m.f_bw_hz = P.fs/2;
    elseif idx3 == 1
        m.f_bw_hz = f_grid(1);
    else
        % Log-linear interpolation
        y1 = mag_n(idx3-1); y2 = mag_n(idx3); target = 10^(-3/20);
        frac = (y1 - target) / (y1 - y2);
        m.f_bw_hz = f_grid(idx3-1) + frac * (f_grid(idx3) - f_grid(idx3-1));
    end

    % H2 noise amplification (white noise at fs -> output RMS / sigma_ADC)
    if m.stable
        theta = linspace(0, pi, 4096);
        z_ej = exp(1j * theta);
        H_Tn = squeeze(freqresp(Tn_tf, theta / Ts));
        H_Su = squeeze(freqresp(Su_tf, theta / Ts));
        m.noise_amp_i = sqrt(trapz(theta, abs(H_Tn).^2) / pi);
        m.noise_amp_v = sqrt(trapz(theta, abs(H_Su).^2) / pi);
        % Linear discrete step response (with fine interpolation for rise time)
        N_step = 400; % 20 ms
        t_d = (0:N_step-1)' * Ts;
        y_d = step(T_tf, t_d);
        sm = compute_step_metrics(t_d, y_d, zeros(size(t_d)), 0.0, 1.0);
        m.tr_ms  = sm.tr_ms;
        m.os_pct = sm.os_pct;
        m.ts2_ms = sm.ts2_ms;
    else
        m.noise_amp_i = NaN;
        m.noise_amp_v = NaN;
        m.tr_ms  = NaN;
        m.os_pct = NaN;
        m.ts2_ms = NaN;
    end
end

function sw = run_wc_sweep(P, wc_grid, delay_half_ticks)
    n = numel(wc_grid);
    sw.wc_rad_s    = wc_grid;
    sw.fc_hz       = wc_grid / (2*pi);
    sw.f_bw_hz     = zeros(1, n);
    sw.PM_deg      = zeros(1, n);
    sw.GM_dB       = zeros(1, n);
    sw.tr_ms       = zeros(1, n);
    sw.os_pct      = zeros(1, n);
    sw.ts2_ms      = zeros(1, n);
    sw.noise_amp_i = zeros(1, n);
    sw.noise_amp_v = zeros(1, n);
    for k = 1:n
        wc = wc_grid(k);
        m = eval_discrete_metrics(P, P.L*wc, P.R*wc, delay_half_ticks, 0, P.R, P.L);
        sw.f_bw_hz(k)     = m.f_bw_hz;
        sw.PM_deg(k)      = m.PM_deg;
        sw.GM_dB(k)       = m.GM_dB;
        sw.tr_ms(k)       = m.tr_ms;
        sw.os_pct(k)      = m.os_pct;
        sw.ts2_ms(k)      = m.ts2_ms;
        sw.noise_amp_i(k) = m.noise_amp_i;
        sw.noise_amp_v(k) = m.noise_amp_v;
    end
end

function [wc_opt, m_opt] = find_optimum_wc(P, delay_half_ticks, pm_min, os_max)
    % Fine bisection / scan to find maximum wc with PM >= pm_min and linear OS < os_max
    wc_scan = linspace(1000, 12000, 1101); % 10 rad/s resolution
    wc_opt = wc_scan(1);
    m_opt = eval_discrete_metrics(P, P.L*wc_opt, P.R*wc_opt, delay_half_ticks, 0, P.R, P.L);
    for k = 1:numel(wc_scan)
        wc = wc_scan(k);
        m = eval_discrete_metrics(P, P.L*wc, P.R*wc, delay_half_ticks, 0, P.R, P.L);
        if m.stable && m.PM_deg >= pm_min && m.os_pct < os_max
            wc_opt = wc;
            m_opt  = m;
        end
    end
end

function sc = get_scheme(S, id)
    idx = find(strcmp({S.id}, id), 1);
    if isempty(idx)
        error('Scheme %s not found', id);
    end
    sc = S(idx);
end

function configure_simulink_scheme(P, sc, omega_e, noise_en, quant_en, dt_en, aw_en, R_act, L_act)
    assignin('base', 'Ts', P.Ts);
    assignin('base', 'kp_d', sc.Kp);
    assignin('base', 'ki_d', sc.Ki);
    assignin('base', 'kp_q', sc.Kp);
    assignin('base', 'ki_q', sc.Ki);
    assignin('base', 'Ld_nom', P.Ld);
    assignin('base', 'Lq_nom', P.Lq);
    assignin('base', 'flux_nom', P.flux);
    assignin('base', 'V_max', P.V_max);
    assignin('base', 'dec_en', double(sc.dec_en));
    assignin('base', 'bemf_en', double(sc.bemf_en));
    assignin('base', 'aw_en', double(aw_en));
    assignin('base', 'cvcr_en', double(sc.cvcr_en));
    assignin('base', 'pwm_delay_half_ticks', double(sc.delay_half_ticks));
    assignin('base', 'lpf_en', double(sc.lpf_en));
    assignin('base', 'omega_e_val', double(omega_e));
    assignin('base', 'noise_en', double(noise_en));
    assignin('base', 'quant_en', double(quant_en));
    assignin('base', 'dt_en', double(dt_en));
    assignin('base', 'R_act', double(R_act));
    assignin('base', 'Ld_act', double(L_act));
    assignin('base', 'Lq_act', double(L_act));
    assignin('base', 'flux_act', P.flux);
end

function [t, log] = run_sim_case(model, P, sc, iq1, t1, iq2_delta, t2, t_stop, omega_e, noise_en, quant_en, dt_en, aw_en, R_act, L_act)
    configure_simulink_scheme(P, sc, omega_e, noise_en, quant_en, dt_en, aw_en, R_act, L_act);
    assignin('base', 'id_step_val', 0.0);
    assignin('base', 'id_step_time', t1);
    assignin('base', 'iq_step1_val', iq1);
    assignin('base', 'iq_step1_time', t1);
    assignin('base', 'iq_step2_delta', iq2_delta);
    assignin('base', 'iq_step2_time', t2);
    assignin('base', 't_stop', t_stop);
    out = sim(model);
    t = out.get('tout');
    log = out.get('sim_log');
end

function m = compute_step_metrics(t, y, vq, t_step, y_target)
    idx = t >= t_step;
    t_rel = t(idx) - t_step;
    y_rel = y(idx);
    vq_rel = vq(idx);

    y10 = 0.10 * y_target;
    y90 = 0.90 * y_target;
    t10 = first_crossing_time(t_rel, y_rel, y10);
    t90 = first_crossing_time(t_rel, y_rel, y90);
    m.tr_ms = (t90 - t10) * 1e3;

    y_pk = max(y_rel);
    m.os_pct = max(0.0, (y_pk - y_target) / abs(y_target) * 100.0);

    % 2% settling time: last time |y - y_target| > 0.02*y_target
    outside = find(abs(y_rel - y_target) > 0.02 * abs(y_target));
    if isempty(outside)
        m.ts2_ms = 0.0;
    elseif outside(end) == numel(t_rel)
        m.ts2_ms = t_rel(end) * 1e3;
    else
        m.ts2_ms = t_rel(outside(end) + 1) * 1e3;
    end
    m.vq_peak = max(abs(vq_rel));
    m.sse_mA  = (y_rel(end) - y_target) * 1e3;
end

function tc = first_crossing_time(t, y, level)
    i = find(y >= level, 1, 'first');
    if isempty(i)
        tc = NaN;
    elseif i == 1
        tc = t(1);
    else
        y1 = y(i-1); y2 = y(i);
        if abs(y2 - y1) < 1e-12
            tc = t(i);
        else
            tc = t(i-1) + (level - y1) / (y2 - y1) * (t(i) - t(i-1));
        end
    end
end

function rec_ms = recovery_time_ms(t, iq, t_rel, band_A)
    idx = t >= t_rel;
    tr = t(idx) - t_rel;
    yr = iq(idx);
    out = find(abs(yr) > band_A);
    if isempty(out)
        rec_ms = 0.0;
    elseif out(end) == numel(tr)
        rec_ms = tr(end) * 1e3;
    else
        rec_ms = tr(out(end) + 1) * 1e3;
    end
end

function stuck_ms = vq_stuck_time_ms(t, vq, t_rel, v_thresh)
    idx = t >= t_rel;
    tr = t(idx) - t_rel;
    vr = vq(idx);
    i = find(vr < v_thresh, 1, 'first');
    if isempty(i)
        stuck_ms = tr(end) * 1e3;
    else
        stuck_ms = tr(i) * 1e3;
    end
end

function rob = run_rl_grid(model, P, sc, R_scales, L_scales)
    nR = numel(R_scales);
    nL = numel(L_scales);
    rob.PM_mat       = zeros(nR, nL);
    rob.GM_mat       = zeros(nR, nL);
    rob.fbw_mat      = zeros(nR, nL);
    rob.small_os_mat = zeros(nR, nL);
    rob.rated_os_mat = zeros(nR, nL);
    rob.t_ms = [];
    rob.iq_envelopes = {};

    for iR = 1:nR
        for iL = 1:nL
            Ra = P.R * R_scales(iR);
            La = P.L * L_scales(iL);
            m = eval_discrete_metrics(P, sc.Kp, sc.Ki, sc.delay_half_ticks, sc.lpf_en, Ra, La);
            rob.PM_mat(iR, iL)       = m.PM_deg;
            rob.GM_mat(iR, iL)       = m.GM_dB;
            rob.fbw_mat(iR, iL)      = m.f_bw_hz;
            rob.small_os_mat(iR, iL) = m.os_pct;

            [t, log] = run_sim_case(model, P, sc, 0.9, 0.0005, 0.0, 0.01, 0.0055, 0.0, 0, 0, 0, 1, Ra, La);
            sm = compute_step_metrics(t, log(:,4), log(:,8), 0.0005, 0.9);
            rob.rated_os_mat(iR, iL) = sm.os_pct;
            [ts, logs] = run_sim_case(model, P, sc, 0.1, 0.0005, 0.0, 0.01, 0.0025, 0.0, 0, 0, 0, 1, Ra, La);
            if isempty(rob.t_ms)
                rob.t_ms = (ts - 0.0005)*1e3;
            end
            rob.iq_envelopes{iR, iL} = logs(:,4) * 10.0; % normalized 0.1 A small-signal step
        end
    end
    [rob.PM_min, idx_pm] = min(rob.PM_mat(:));
    [r_idx, l_idx] = ind2sub(size(rob.PM_mat), idx_pm);
    rob.worst_RL_PM = [R_scales(r_idx), L_scales(l_idx)];
    rob.GM_min       = min(rob.GM_mat(:));
    rob.small_os_max = max(rob.small_os_mat(:));
    rob.rated_os_max = max(rob.rated_os_mat(:));
end

% =========================================================================
% PLOTTING FUNCTIONS (All visible in MATLAB Desktop + Exported High-DPI PNG)
% =========================================================================

function plot_fig1(out_dir, P, sw15, sw10, S)
    f = figure(101);
    set(f, 'Visible', 'on', 'Name', 'Fig1: Bandwidth, Stability Margins & Bode Sweep', ...
        'Position', [40 60 1320 820], 'Color', 'w');
    clf(f);
    tl = tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, 'WK4310H (20 kHz, Backward Euler PI): Discrete Bandwidth, Margins & Bode Analysis', ...
        'FontSize', 13, 'FontWeight', 'bold');

    % (1,1) Closed-loop -3dB BW vs target fc
    nexttile; hold on; grid on;
    plot(sw15.fc_hz, sw15.f_bw_hz, 'b-', 'LineWidth', 2.0, 'DisplayName', '1.5 Ts (Current OCPE)');
    plot(sw10.fc_hz, sw10.f_bw_hz, 'r--', 'LineWidth', 2.0, 'DisplayName', '1.0 Ts (Early-PWM)');
    plot([0 2000], [0 2000], 'k:', 'LineWidth', 1.0, 'DisplayName', 'Ideal 1st-order f_{bw} = f_c');
    mark_ids = {'S0', 'S1b', 'S2_600', 'S2', 'S3a', 'S3b_15Ts', 'S5', 'S3b_10Ts'};
    offsets  = [35 -80; 35 -90; 35 -90; -140 120; 40 -120; -260 -130; -160 140; 35 -120];
    for k = 1:numel(mark_ids)
        sc = get_scheme(S, mark_ids{k});
        col = 'b'; if sc.delay_half_ticks == 1, col = 'r'; end
        plot(sc.fc_hz, sc.f_bw_hz, 'o', 'MarkerSize', 6.5, 'MarkerFaceColor', col, 'Color', 'k', 'HandleVisibility', 'off');
        text(sc.fc_hz + offsets(k,1), sc.f_bw_hz + offsets(k,2), sc.id, ...
            'FontSize', 8.5, 'FontWeight', 'bold', 'Color', col, 'Interpreter', 'none');
    end
    xlabel('Target PZC Frequency f_c = \omega_c / 2\pi [Hz]');
    ylabel('Measured Closed-Loop -3 dB BW f_{bw} [Hz]');
    title('(a) Closed-Loop -3 dB Bandwidth vs Target f_c');
    legend('Location', 'northwest');
    xlim([0 2000]); ylim([0 4400]);

    % (1,2) PM & GM vs target fc
    nexttile; hold on; grid on;
    yyaxis left;
    plot(sw15.fc_hz, sw15.PM_deg, 'b-', 'LineWidth', 2.0, 'DisplayName', 'PM (1.5 Ts)');
    plot(sw10.fc_hz, sw10.PM_deg, 'r--', 'LineWidth', 2.0, 'DisplayName', 'PM (1.0 Ts Early-PWM)');
    yline(60, 'k--', 'PM = 60 deg', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    yline(45, 'm:',  'PM = 45 deg', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    ylabel('Phase Margin [deg]');
    ylim([15 95]);
    yyaxis right;
    plot(sw15.fc_hz, sw15.GM_dB, 'b:', 'LineWidth', 1.5, 'DisplayName', 'GM (1.5 Ts)');
    plot(sw10.fc_hz, sw10.GM_dB, 'r:', 'LineWidth', 1.5, 'DisplayName', 'GM (1.0 Ts)');
    ylabel('Gain Margin [dB]');
    ylim([0 28]);
    xlabel('Target PZC Frequency f_c [Hz]');
    title('(b) Phase Margin & Gain Margin vs Target f_c');
    legend('Location', 'northeast');
    xlim([0 2000]);

    % (2,1) Closed-loop Bode Magnitude for key schemes
    nexttile; hold on; grid on;
    f_bode = logspace(1.5, log10(P.fs/2 * 0.98), 1500);
    w_bode = 2*pi*f_bode;
    bode_list = {'S0', 'S1b', 'S1b_LPF', 'S2', 'S3a', 'S3b_15Ts', 'S3b_10Ts', 'S4_S3a'};
    styles = {'k-', 'c-', 'c--', 'b-', 'g-', 'r-', 'm--', 'k--'};
    for k = 1:numel(bode_list)
        sc = get_scheme(S, bode_list{k});
        [~, T_tf] = build_discrete_tfs(P, sc.Kp, sc.Ki, sc.delay_half_ticks, sc.lpf_en, P.R, P.L);
        mag_dB = 20*log10(squeeze(abs(freqresp(T_tf, w_bode))));
        semilogx(f_bode, mag_dB, styles{k}, 'LineWidth', 1.7, ...
            'DisplayName', sprintf('%s (BW=%.0f Hz, PM=%.1f^o)', strrep(sc.id,'_','\_'), sc.f_bw_hz, sc.PM_deg));
    end
    yline(-3, 'k:', '-3 dB', 'HandleVisibility', 'off');
    set(gca, 'XScale', 'log');
    xlabel('Frequency [Hz]');
    ylabel('Closed-Loop |T(e^{j\omega T_s})| [dB]');
    title('(c) Closed-Loop Frequency Response (Key Schemes)');
    legend('Location', 'southwest', 'FontSize', 7.8);
    xlim([50 8000]); ylim([-20 10]);

    % (2,2) Noise Amplification & Linear Overshoot vs target fc
    nexttile; hold on; grid on;
    yyaxis left;
    plot(sw15.fc_hz, sw15.os_pct, 'b-', 'LineWidth', 2.0, 'DisplayName', 'Linear OS (1.5 Ts) [%]');
    plot(sw10.fc_hz, sw10.os_pct, 'r--', 'LineWidth', 2.0, 'DisplayName', 'Linear OS (1.0 Ts) [%]');
    yline(5, 'k--', 'OS = 5%', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    ylabel('Small-Signal Step Overshoot [%]');
    ylim([0 45]);
    yyaxis right;
    plot(sw15.fc_hz, sw15.noise_amp_v, 'b:', 'LineWidth', 1.6, 'DisplayName', 'Voltage Noise Amp N_v (1.5 Ts) [V/A]');
    plot(sw10.fc_hz, sw10.noise_amp_v, 'r:', 'LineWidth', 1.6, 'DisplayName', 'Voltage Noise Amp N_v (1.0 Ts) [V/A]');
    ylabel('Command Voltage Noise Amp N_v [V/A]');
    ylim([0 40]);
    xlabel('Target PZC Frequency f_c [Hz]');
    title('(d) Step Overshoot & ADC-to-Voltage Noise Amplification');
    legend('Location', 'northwest', 'FontSize', 8.2);
    xlim([0 2000]);

    drawnow;
    exportgraphics(f, fullfile(out_dir, 'fig1_bode_bw_pm_sweep.png'), 'Resolution', 220);
end

function plot_fig2(out_dir, P, sim_rated, sim_small, S)
    f = figure(102);
    set(f, 'Visible', 'on', 'Name', 'Fig2: Simulink Step Response Comparison', ...
        'Position', [80 80 1320 820], 'Color', 'w');
    clf(f);
    tl = tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, 'Simulink Closed-Loop Nonlinear Step Response (WK4310H, V_{max} = 8.314 V)', ...
        'FontSize', 13, 'FontWeight', 'bold');

    plot_ids = {'S0', 'S1b', 'S2_600', 'S2', 'S3a', 'S3b_15Ts', 'S3b_10Ts', 'S5'};
    cols = lines(numel(plot_ids));

    % (1,1) Rated step 0 -> 0.9 A iq(t)
    nexttile; hold on; grid on;
    for k = 1:numel(plot_ids)
        sid = plot_ids{k};
        d = sim_rated.(sid);
        lw = 1.6; ls = '-';
        if strcmp(sid, 'S2') || strcmp(sid, 'S5'), lw = 2.3; end
        if strcmp(sid, 'S1b_LPF') || strcmp(sid, 'S3b_10Ts'), ls = '--'; end
        plot(d.t_ms, d.iq, 'Color', cols(k,:), 'LineStyle', ls, 'LineWidth', lw, ...
            'DisplayName', sprintf('%s (t_r=%.2fms, OS=%.1f%%)', strrep(sid,'_','\_'), d.metrics.tr_ms, d.metrics.os_pct));
    end
    yline(0.9, 'k:', 'Ref = 0.9 A', 'HandleVisibility', 'off');
    xlabel('Time from Step [ms]'); ylabel('i_q [A]');
    title('(a) Rated Current Step (0 \rightarrow 0.9 A) in Simulink');
    legend('Location', 'southeast', 'FontSize', 7.8);
    xlim([-0.1 3.5]); ylim([0 1.25]);

    % (1,2) Rated step vq(t) vs V_max
    nexttile; hold on; grid on;
    for k = 1:numel(plot_ids)
        sid = plot_ids{k};
        d = sim_rated.(sid);
        lw = 1.5; ls = '-';
        if strcmp(sid, 'S2') || strcmp(sid, 'S5'), lw = 2.2; end
        if strcmp(sid, 'S1b_LPF') || strcmp(sid, 'S3b_10Ts'), ls = '--'; end
        plot(d.t_ms, d.vq, 'Color', cols(k,:), 'LineStyle', ls, 'LineWidth', lw, 'DisplayName', strrep(sid,'_','\_'));
    end
    yline(P.V_max, 'r--', sprintf('V_{max} = %.2f V (D_{max}=0.8)', P.V_max), ...
        'LineWidth', 1.4, 'HandleVisibility', 'off');
    xlabel('Time from Step [ms]'); ylabel('v_q Command [V]');
    title('(b) Voltage Command v_q(t) & V_{max} Circle Saturation');
    legend('Location', 'northeast', 'NumColumns', 2, 'FontSize', 8);
    xlim([-0.1 2.0]); ylim([0 9.5]);

    % (2,1) Small-signal step 0 -> 0.1 A (unsaturated, including S4 Exact PZC)
    nexttile; hold on; grid on;
    small_ids = {'S0', 'S1b', 'S2', 'S3a', 'S4_S3a', 'S3b_15Ts', 'S3b_10Ts', 'S5'};
    cols2 = lines(numel(small_ids));
    for k = 1:numel(small_ids)
        sid = small_ids{k};
        d = sim_small.(sid);
        lw = 1.6; ls = '-';
        if strcmp(sid, 'S4_S3a') || strcmp(sid, 'S3b_10Ts'), ls = '--'; end
        if strcmp(sid, 'S2'), lw = 2.3; end
        plot(d.t_ms, d.iq * 10, 'Color', cols2(k,:), 'LineStyle', ls, 'LineWidth', lw, ...
            'DisplayName', sprintf('%s (t_r=%.2fms, OS=%.1f%%)', strrep(sid,'_','\_'), d.metrics.tr_ms, d.metrics.os_pct));
    end
    yline(1.0, 'k:', 'Normalized Ref', 'HandleVisibility', 'off');
    xlabel('Time from Step [ms]'); ylabel('Normalized i_q / i_q^*');
    title('(c) Small-Signal Step (0 \rightarrow 0.1 A, Unsaturated; incl. S4 Exact PZC)');
    legend('Location', 'southeast', 'FontSize', 7.8);
    xlim([-0.05 2.5]); ylim([0 1.38]);

    % (2,2) Bar chart: Rise Time & Overshoot (Rated 0.9 A)
    nexttile; hold on; grid on;
    bar_ids = {'S0', 'S1a', 'S1b', 'S1b_LPF', 'S2_600', 'S2', 'S3a', 'S3b_15Ts', 'S3b_10Ts', 'S5'};
    nb = numel(bar_ids);
    tr_vals = zeros(1, nb); os_vals = zeros(1, nb);
    for k = 1:nb
        sc = get_scheme(S, bar_ids{k});
        tr_vals(k) = sc.sim_rated_tr_ms;
        os_vals(k) = sc.sim_rated_os_pct;
    end
    x = 1:nb;
    yyaxis left;
    bar(x - 0.18, tr_vals, 0.35, 'FaceColor', [0.2 0.5 0.85], 'DisplayName', '10-90% Rise Time [ms]');
    ylabel('10-90% Rise Time [ms]');
    ylim([0 max(tr_vals)*1.2]);
    yyaxis right;
    bar(x + 0.18, os_vals, 0.35, 'FaceColor', [0.9 0.35 0.2], 'DisplayName', 'Overshoot [%]');
    ylabel('Rated Step Overshoot [%]');
    ylim([0 max(max(os_vals)*1.2, 10)]);
    set(gca, 'XTick', x, 'XTickLabel', bar_ids, 'XTickLabelRotation', 25, 'TickLabelInterpreter', 'none');
    title('(d) Rated Step Metrics Comparison across Schemes');
    legend('Location', 'northeast');

    drawnow;
    exportgraphics(f, fullfile(out_dir, 'fig2_step_comparison.png'), 'Resolution', 220);
end

function plot_fig3(out_dir, P, t3a, l3a_nodec, l3a_dec, l3a_cvcr, l3a_dec_L, l3a_cvcr_L, ...
    t3b, l3b_aw, l3b_noaw, l3b_nodec, l3b_cvcr)
    f = figure(103);
    set(f, 'Visible', 'on', 'Name', 'Fig3: High-Speed Decoupling & Voltage Saturation', ...
        'Position', [120 100 1320 820], 'Color', 'w');
    clf(f);
    tl = tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, 'High-Speed Cross-Coupling (250 rpm) & Voltage-Circle Saturation Recovery (504 rpm)', ...
        'FontSize', 13, 'FontWeight', 'bold');

    t3a_ms = (t3a - 0.001)*1e3;
    t3b_ms = (t3b - 0.001)*1e3;

    % (1,1) 250 rpm id cross-coupling spike
    nexttile; hold on; grid on;
    plot(t3a_ms, l3a_nodec(:,3)*1e3,  'r-',  'LineWidth', 1.8, 'DisplayName', 'No Decoupling / No BEMF');
    plot(t3a_ms, l3a_dec(:,3)*1e3,    'b-',  'LineWidth', 2.0, 'DisplayName', 'FW Decouple + BEMF (Nom L)');
    plot(t3a_ms, l3a_dec_L(:,3)*1e3,  'b--', 'LineWidth', 1.6, 'DisplayName', 'FW Decouple + BEMF (L+25%)');
    plot(t3a_ms, l3a_cvcr(:,3)*1e3,   'g-',  'LineWidth', 1.8, 'DisplayName', 'CVCR Ext (Nom L)');
    plot(t3a_ms, l3a_cvcr_L(:,3)*1e3, 'm:',  'LineWidth', 1.8, 'DisplayName', 'CVCR Ext (L+25%)');
    xlabel('Time from i_q Step [ms]'); ylabel('i_d Coupling Error [mA]');
    title('(a) 250 rpm (\omega_e=366.5 rad/s): i_d Cross-Coupling during 0 \rightarrow 0.9 A i_q Step');
    legend('Location', 'northeast', 'FontSize', 8);
    xlim([-0.2 3.0]);

    % (1,2) 250 rpm iq tracking
    nexttile; hold on; grid on;
    plot(t3a_ms, l3a_nodec(:,4),  'r-',  'LineWidth', 1.8, 'DisplayName', 'No Decoupling / No BEMF');
    plot(t3a_ms, l3a_dec(:,4),    'b-',  'LineWidth', 2.0, 'DisplayName', 'FW Decouple + BEMF (Nom L)');
    plot(t3a_ms, l3a_cvcr(:,4),   'g--', 'LineWidth', 1.8, 'DisplayName', 'CVCR Ext (Nom L)');
    plot(t3a_ms, l3a_dec_L(:,4),  'k:',  'LineWidth', 1.5, 'DisplayName', 'FW Decouple (L+25%)');
    yline(0.9, 'k:', 'Ref = 0.9 A', 'HandleVisibility', 'off');
    xlabel('Time from i_q Step [ms]'); ylabel('i_q [A]');
    title('(b) 250 rpm: i_q Step Tracking (BEMF = 4.01 V, Unsat Margin = 4.30 V)');
    legend('Location', 'southeast', 'FontSize', 8);
    xlim([-0.2 3.5]); ylim([-0.15 1.05]);

    % (2,1) 504 rpm saturation & anti-windup recovery iq(t)
    nexttile; hold on; grid on;
    plot(t3b_ms, l3b_aw(:,2),    'k:',  'LineWidth', 1.3, 'DisplayName', 'i_q^* Pulse (0.9 \rightarrow 0 A)');
    plot(t3b_ms, l3b_aw(:,4),    'b-',  'LineWidth', 2.2, 'DisplayName', 'FW Back-Calc Anti-Windup');
    plot(t3b_ms, l3b_noaw(:,4),  'r-',  'LineWidth', 1.8, 'DisplayName', 'No Anti-Windup (Windup Lag)');
    plot(t3b_ms, l3b_nodec(:,4), 'm--', 'LineWidth', 1.6, 'DisplayName', 'No BEMF FF + Back-Calc AW');
    plot(t3b_ms, l3b_cvcr(:,4),  'g-.', 'LineWidth', 1.6, 'DisplayName', 'CVCR Ext + Back-Calc AW');
    xlabel('Time from Step [ms]'); ylabel('i_q [A]');
    title('(c) 504 rpm (BEMF=8.09 V \approx 97.3% V_{max}): Saturation & Desat Recovery');
    legend('Location', 'northeast', 'FontSize', 7.8);
    xlim([-0.3 7.5]); ylim([-0.35 0.95]);

    % (2,2) 504 rpm vq(t) vs V_max
    nexttile; hold on; grid on;
    plot(t3b_ms, l3b_aw(:,8),    'b-',  'LineWidth', 2.2, 'DisplayName', 'v_q (FW Back-Calc AW)');
    plot(t3b_ms, l3b_noaw(:,8),  'r-',  'LineWidth', 1.8, 'DisplayName', 'v_q (No Anti-Windup)');
    plot(t3b_ms, l3b_nodec(:,8), 'm--', 'LineWidth', 1.6, 'DisplayName', 'v_q (No BEMF FF)');
    yline(P.V_max,    'k--', sprintf('V_{max} = %.3f V', P.V_max), 'HandleVisibility', 'off');
    yline(P.bemf_nom, 'c:',  sprintf('BEMF = %.3f V', P.bemf_nom), 'HandleVisibility', 'off');
    xlabel('Time from Step [ms]'); ylabel('v_q Command [V]');
    title('(d) 504 rpm: v_q Saturation Clamp & Anti-Windup Desaturation');
    legend('Location', 'southeast', 'FontSize', 8);
    xlim([-0.3 7.5]); ylim([-1.0 9.2]);

    drawnow;
    exportgraphics(f, fullfile(out_dir, 'fig3_decoupling_saturation.png'), 'Resolution', 220);
end

function plot_fig4(out_dir, P, R_scales, L_scales, rob_s2, rob_s3a, noise_res)
    f = figure(104);
    set(f, 'Visible', 'on', 'Name', 'Fig4: R/L Perturbation & Noise/Deadtime Robustness', ...
        'Position', [160 120 1320 820], 'Color', 'w');
    clf(f);
    tl = tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, 'Robustness Analysis: R/L Perturbation (0.85-1.35 R_0, 0.75-1.25 L_0) & ADC Noise + 200 ns Deadtime', ...
        'FontSize', 13, 'FontWeight', 'bold');

    R_lbl = arrayfun(@(x) sprintf('%.2fR', x), R_scales, 'UniformOutput', false);
    L_lbl = arrayfun(@(x) sprintf('%.3gL', x), L_scales, 'UniformOutput', false);

    % (1,1) S2 PM heatmap
    nexttile;
    imagesc(rob_s2.PM_mat, [35 75]); colorbar; colormap(gca, parula);
    set(gca, 'XTick', 1:numel(L_scales), 'XTickLabel', L_lbl, 'YTick', 1:numel(R_scales), 'YTickLabel', R_lbl);
    xlabel('Inductance Perturbation'); ylabel('Resistance Perturbation');
    title(sprintf('(a) S2 Phase Margin [deg] (Min = %.1f^o)', rob_s2.PM_min));
    annotate_heatmap(rob_s2.PM_mat);

    % (1,2) S3a PM heatmap
    nexttile;
    imagesc(rob_s3a.PM_mat, [35 75]); colorbar; colormap(gca, parula);
    set(gca, 'XTick', 1:numel(L_scales), 'XTickLabel', L_lbl, 'YTick', 1:numel(R_scales), 'YTickLabel', R_lbl);
    xlabel('Inductance Perturbation'); ylabel('Resistance Perturbation');
    title(sprintf('(b) S3a (TN109 1.5Ts) Phase Margin [deg] (Min = %.1f^o)', rob_s3a.PM_min));
    annotate_heatmap(rob_s3a.PM_mat);

    % (2,1) Perturbed Simulink step envelopes S2 vs S3a
    nexttile; hold on; grid on;
    for iR = 1:numel(R_scales)
        for iL = 1:numel(L_scales)
            plot(rob_s3a.t_ms, rob_s3a.iq_envelopes{iR, iL}, 'Color', [1.0 0.65 0.65], 'LineWidth', 0.8, 'HandleVisibility', 'off');
            plot(rob_s2.t_ms,  rob_s2.iq_envelopes{iR, iL},  'Color', [0.55 0.75 1.0], 'LineWidth', 0.8, 'HandleVisibility', 'off');
        end
    end
    p1 = plot(rob_s2.t_ms,  rob_s2.iq_envelopes{3, 3},  'b-', 'LineWidth', 2.2, ...
        'DisplayName', sprintf('S2 Nom + 25-pt Envelope (Max OS=%.1f%%)', rob_s2.small_os_max));
    p2 = plot(rob_s3a.t_ms, rob_s3a.iq_envelopes{3, 3}, 'r--', 'LineWidth', 2.0, ...
        'DisplayName', sprintf('S3a Nom + 25-pt Envelope (Max OS=%.1f%%)', rob_s3a.small_os_max));
    yline(1.0, 'k:', 'HandleVisibility', 'off');
    xlabel('Time from Step [ms]'); ylabel('Normalized i_q / i_q^*');
    title('(c) Small-Signal Step Envelopes under 25-Point R/L Perturbation');
    legend([p1 p2], 'Location', 'southeast', 'FontSize', 8.5);
    xlim([-0.05 1.2]); ylim([0 1.25]);

    % (2,2) Noise + Quantization + 200 ns Deadtime RMS bar chart
    nexttile; hold on; grid on;
    n_ids = {noise_res.id};
    iq_rms = [noise_res.iq_rms_mA];
    vq_rms = [noise_res.vq_rms_mV];
    x = 1:numel(n_ids);
    yyaxis left;
    bar(x - 0.18, iq_rms, 0.35, 'FaceColor', [0.2 0.6 0.4], 'DisplayName', 'Steady-State i_q Ripple RMS [mA]');
    ylabel('True i_q Ripple RMS [mA]');
    ylim([0 max(iq_rms)*1.3]);
    yyaxis right;
    bar(x + 0.18, vq_rms, 0.35, 'FaceColor', [0.85 0.45 0.15], 'DisplayName', 'Command v_q Noise RMS [mV]');
    ylabel('Command v_q Noise RMS [mV]');
    ylim([0 max(vq_rms)*1.3]);
    set(gca, 'XTick', x, 'XTickLabel', n_ids, 'XTickLabelRotation', 20, 'TickLabelInterpreter', 'none');
    title(sprintf('(d) Noise + 12-bit Quant + 200ns DT (\\sigma_{ADC}=%.0f mA)', P.adc_sigma_A*1e3));
    legend('Location', 'northwest');

    drawnow;
    exportgraphics(f, fullfile(out_dir, 'fig4_robustness_rl_noise.png'), 'Resolution', 220);
end

function annotate_heatmap(M)
    [nr, nc] = size(M);
    for r = 1:nr
        for c = 1:nc
            val = M(r, c);
            col = 'k'; if val < 48, col = 'w'; end
            text(c, r, sprintf('%.1f', val), 'HorizontalAlignment', 'center', ...
                'FontSize', 9, 'FontWeight', 'bold', 'Color', col);
        end
    end
end
