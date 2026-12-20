function results = run_sim2real_study()
%RUN_SIM2REAL_STUDY C2208 bench Sim-to-Real study (3 core interview waveforms).
%   Reads the 11 guarded bench captures in real_data/, runs the Simulink
%   current-loop model with C2208 parameters (R=10.1 Ohm, L=1.5 mH, flux=0),
%   exports fig5/fig6/fig7 PNGs (all figures Visible=on) and sim2real_metrics.json.

    out_dir = fileparts(mfilename('fullpath'));
    cd(out_dir);
    real_dir = fullfile(out_dir, 'real_data');
    P = params_c2208();
    model = 'wk4310h_current_loop';
    if bdIsLoaded(model)
        close_system(model, 0);
    end
    load_system(fullfile(out_dir, [model '.slx']));
    patch_model_in_memory(model);
    open_system(model);

    % Close stale study figures
    for fid = 201:203
        if ishandle(fid), close(fid); end
    end

    % ---- run catalogue ---------------------------------------------------
    names = { ...
        'g1_small_s0', 'g1_small_s2', 'g1_small_s1b_lpf', ...
        'g2_large_s2_600', 'g2_large_s3b_old_aw', 'g2_large_s3b_planA_aw', ...
        'g2_sat_s2_old_aw', 'g2_sat_s2_planA_aw', ...
        'g3_noise_s0', 'g3_noise_s2', 'g3_noise_s1b_lpf'};

    cfg = struct();
    cfg.g1_small_s0         = mk_cfg('S0',        1000,  0.10, 0, 0, 24.0, 0, 0);
    cfg.g1_small_s2         = mk_cfg('S2',        6710,  0.10, 0, 0, 24.0, 0, 0);
    cfg.g1_small_s1b_lpf    = mk_cfg('S1b_LPF',   2670,  0.10, 1, 0, 24.0, 0, 0);
    cfg.g2_large_s2_600     = mk_cfg('S2_600',    3770,  0.45, 0, 0, 14.0, 0, 0);
    cfg.g2_large_s3b_old_aw = mk_cfg('S3b_oldAW', 10000, 0.45, 0, 1, 14.0, 0, 0);
    cfg.g2_large_s3b_planA_aw = mk_cfg('S3b_planA', 10000, 0.45, 0, 0, 14.0, 0, 0);
    cfg.g2_sat_s2_old_aw    = mk_cfg('S2_oldAW',  6710,  0.60, 0, 1, 14.0, 0, 1);
    cfg.g2_sat_s2_planA_aw  = mk_cfg('S2_planA',  6710,  0.60, 0, 0, 14.0, 0, 1);
    cfg.g3_noise_s0         = mk_cfg('S0',        1000,  0.00, 0, 0, 24.0, 1, 0);
    cfg.g3_noise_s2         = mk_cfg('S2',        6710,  0.00, 0, 0, 24.0, 1, 0);
    cfg.g3_noise_s1b_lpf    = mk_cfg('S1b_LPF',   2670,  0.00, 1, 0, 24.0, 1, 0);

    runs = struct();
    real = struct();
    sim = struct();

    for k = 1:numel(names)
        nm = names{k};
        c = cfg.(nm);
        fprintf('\n[real] %s (%s, wc=%.0f, target=%.2f A, lpf=%d, oldAW=%d, Vbus=%.1f V)\n', ...
            nm, c.scheme, c.wc_rad_s, c.target_A, c.lpf_en, c.old_aw, c.vbus_V);
        r = load_real_run(real_dir, nm, c, P);
        real.(nm) = r;
        fprintf('  zero=[%.4f %.4f %.4f] trips=%d errors=%d ovp=%d overruns=%d bb=%d frozen=%d\n', ...
            r.zero_offset(1), r.zero_offset(2), r.zero_offset(3), ...
            r.status.trips, r.status.errors, r.status.ovp, ...
            r.status.isr_overruns, r.status.bb_total, r.status.bb_frozen);
        fprintf('  raw KCL max=%.1f mA common_mode_spikes(|KCL|>25mA)=%d\n', ...
            r.raw_kcl_max_mA, r.common_mode_spikes);
        fprintf('  real metrics: tr=%.4f ms t80=%.4f ms OS=%.2f%% SSE=%.2f mA dip=%.2f mA rec=%.3f ms idRMS=%.3f mA vdRMS=%.2f mV\n', ...
            r.metrics.rise_time_ms, r.metrics.t80_ms, r.metrics.overshoot_pct, ...
            r.metrics.steady_error_mA, r.metrics.undershoot_mA, r.metrics.recovery_ms, ...
            r.metrics.id_rms_ctrl_mA, r.metrics.vd_rms_mV);

        % Simulink run (ideal for step groups; noise+quant+200ns deadtime for g3)
        if c.noise_run
            noise_en = 1; quant_en = 1; dt_en = 1;
        else
            noise_en = 0; quant_en = 0; dt_en = 0;
        end
        s = run_sim_case(model, P, c, noise_en, quant_en, dt_en, 2, 0);
        s.metrics = compute_metrics(s.id_meas, s.vd_cmd * 1e3, c, P);
        if ~c.noise_run
            % Step overlays use the plant current (ideal sim => same as id_meas)
            s.metrics = compute_metrics(s.id_true, s.vd_cmd * 1e3, c, P);
        end
        sim.(nm) = s;
        fprintf('  sim  metrics: tr=%.4f ms t80=%.4f ms OS=%.2f%% SSE=%.2f mA dip=%.2f mA rec=%.3f ms idRMS=%.3f mA vdRMS=%.2f mV\n', ...
            s.metrics.rise_time_ms, s.metrics.t80_ms, s.metrics.overshoot_pct, ...
            s.metrics.steady_error_mA, s.metrics.undershoot_mA, s.metrics.recovery_ms, ...
            s.metrics.id_rms_ctrl_mA, s.metrics.vd_rms_mV);

        runs.(nm) = struct( ...
            'config', c, ...
            'zero_offset', r.zero_offset, ...
            'status', r.status, ...
            'real', r.metrics, ...
            'sim', s.metrics, ...
            'raw_kcl_max_mA', r.raw_kcl_max_mA, ...
            'raw_kcl_rms_mA', r.raw_kcl_rms_mA, ...
            'common_mode_spikes', r.common_mode_spikes, ...
            'raw_zero_codes', r.raw_zero_codes);
    end

    % ---- delay sensitivity for S2 small step (1.0 / 1.5 / 2.0 / 2.5 Ts) --
    fprintf('\n=== Delay sensitivity (g1_small_s2) ===\n');
    c_s2 = cfg.g1_small_s2;
    delay_results = struct();
    delay_names = {'delay_1_0Ts', 'delay_1_5Ts', 'delay_2_0Ts', 'delay_2_5Ts'};
    delay_half = [1, 2, 3, 4];
    for j = 1:4
        sd = run_sim_case(model, P, c_s2, 0, 0, 0, delay_half(j), 0);
        md = compute_metrics(sd.id_true, sd.vd_cmd * 1e3, c_s2, P);
        % RMSE over ticks 100..300 (0..10 ms after step)
        a = 101:301;
        md.rmse_mA = sqrt(mean((sd.id_true(a) - real.g1_small_s2.id_d(a)).^2)) * 1e3;
        delay_results.(delay_names{j}) = struct( ...
            'delay_Ts', 1.0 + 0.5*(delay_half(j)-1), ...
            'metrics', md);
        fprintf('  %s: tr=%.4f ms t80=%.4f ms OS=%.2f%% RMSE=%.3f mA\n', ...
            delay_names{j}, md.rise_time_ms, md.t80_ms, md.overshoot_pct, md.rmse_mA);
    end
    rmse_vals = [delay_results.delay_1_0Ts.metrics.rmse_mA, ...
                 delay_results.delay_1_5Ts.metrics.rmse_mA, ...
                 delay_results.delay_2_0Ts.metrics.rmse_mA, ...
                 delay_results.delay_2_5Ts.metrics.rmse_mA];
    [~, best_idx] = min(rmse_vals);
    delay_results.best_delay_Ts = 1.0 + 0.5*(delay_half(best_idx)-1);
    delay_results.best_delay_name = delay_names{best_idx};
    fprintf('  Best-fit delay = %.1f Ts (%s)\n', delay_results.best_delay_Ts, delay_results.best_delay_name);

    % ---- plots -----------------------------------------------------------
    plot_fig5(out_dir, P, cfg, real, sim, delay_results, delay_names);
    plot_fig6(out_dir, P, cfg, real, sim);
    plot_fig7(out_dir, P, cfg, real, sim);

    % ---- JSON ------------------------------------------------------------
    results = struct();
    results.params = struct( ...
        'motor', 'Dongxingwei C2208 120KV high-resistance', ...
        'R_ohm', P.R, 'L_h', P.L, 'flux_wb', P.flux, ...
        'fs_hz', P.fs, 'Ts_s', P.Ts, 'D_max', P.D_max, ...
        'deadtime_s', P.deadtime_s, 'sox_amps_per_lsb', P.SOX_A_per_LSB, ...
        'adc_sigma_A', P.adc_sigma_A, 'alpha_lpf', P.alpha_lpf, ...
        'V_max_24V', P.Vmax_24, 'V_max_14V', P.Vmax_14);
    results.runs = runs;
    results.delay_sensitivity = delay_results;
    results.note_3phase = ['Real i_d uses 3-phase zero-sum Clarke: ' ...
        '(2*i_a - i_b - i_c)/3, with per-run adc0 zero offsets. ' ...
        'raw_kcl_max_mA/common_mode_spikes report the raw three-phase sum ' ...
        'residual before 3-phase Clarke rejection (threshold 25 mA).'];
    results.note_2omega = ['Low-speed constant-torque rotating 2*omega_e ripple ' ...
        'self-calibration comparison requires WK4310H + MT6701 encoder and was not ' ...
        'captured with C2208 (no encoder magnet); to be re-collected after hardware swap.'];

    json_path = fullfile(out_dir, 'sim2real_metrics.json');
    fid = fopen(json_path, 'w');
    fprintf(fid, '%s\n', jsonencode(results));
    fclose(fid);
    close_system(model, 0);
    fprintf('\n[run_sim2real_study] Wrote %s and fig5/fig6/fig7 PNGs.\n', json_path);
end

% =========================================================================
function c = mk_cfg(scheme, wc, target, lpf_en, old_aw, vbus, noise_run, sat_run)
    c = struct('scheme', scheme, 'wc_rad_s', wc, 'target_A', target, ...
        'lpf_en', lpf_en, 'old_aw', old_aw, 'vbus_V', vbus, ...
        'noise_run', noise_run, 'sat_run', sat_run, ...
        'voltage_V', vbus, 'current_limit_A', 0.5);
end

function P = params_c2208()
    P.R = 10.1;
    P.L = 1.5e-3;
    P.Ld = P.L;
    P.Lq = P.L;
    P.flux = 0.0;
    P.Vbus = 24.0;
    P.fs = 20000.0;
    P.Ts = 1.0 / P.fs;
    P.D_max = 0.80;
    P.deadtime_s = 200e-9;
    P.SOX_A_per_LSB = 2.5 / 4096.0 / ((1.0 / 9200.0) * 2495.0);
    P.adc_sigma_A = 0.003;
    P.alpha_lpf = 0.37578;
    P.Vmax_24 = (2.0 * P.D_max - 1.0) / sqrt(3.0) * 24.0;
    P.Vmax_14 = (2.0 * P.D_max - 1.0) / sqrt(3.0) * 14.0;
    P.i_dt_smooth = 0.015;
    P.noise_window_ticks = 200:959;   % 0-based ticks 200..959
    P.step_up_tick = 100;
    P.step_down_tick = 500;
end

function r = load_real_run(real_dir, name, c, P)
    rtt_path = fullfile(real_dir, [name '_rtt.log']);
    rtt = fileread(rtt_path);
    off_tok = regexp(rtt, 'adc0 n=32 a=([0-9.]+) b=([0-9.]+) c=([0-9.]+)', 'tokens', 'once');
    assert(~isempty(off_tok), 'adc0 line missing in %s', rtt_path);
    off = str2double(off_tok);
    T = readtable(fullfile(real_dir, [name '.csv']));
    V = readtable(fullfile(real_dir, [name '_vd.csv']));
    assert(height(T) == 960 && height(V) == 960, 'unexpected row count in %s', name);
    ia = -(double(T.code_a) - off(1)) * P.SOX_A_per_LSB;
    ib = -(double(T.code_b) - off(2)) * P.SOX_A_per_LSB;
    ic = -(double(T.code_c) - off(3)) * P.SOX_A_per_LSB;
    id_d = (2.0 * ia - ib - ic) / 3.0;
    raw_kcl_mA = (ia + ib + ic) * 1e3;
    vd_mv = double(V.vd_mv);

    st = struct();
    st.trips = get_num(rtt, 'trips=(\d+)');
    st.errors = get_num(rtt, 'errors=(\d+)');
    st.ovp = get_num(rtt, 'ovp=(\d+)');
    st.isr_overruns = get_num(rtt, 'isr_overruns=(\d+)');
    st.isr_count = get_num(rtt, 'isr_count=(\d+)');
    st.bb_total = get_num(rtt, 'bb_total=(\d+)');
    frozen_tok = regexp(rtt, 'bb_frozen=(\w+)', 'tokens', 'once');
    st.bb_frozen = strcmp(frozen_tok{1}, 'true');
    st.adc_errors = st.errors;
    st.ka = struct();
    meta_path = fullfile(real_dir, [name '_meta.json']);
    if exist(meta_path, 'file')
        meta = jsondecode(fileread(meta_path));
        st.ka.voltage_set = meta.voltage;
        st.ka.current_set = meta.current;
        if isfield(meta, 'final_off') && isfield(meta.final_off, 'status') && ...
                isfield(meta.final_off.status, 'details')
            d = meta.final_off.status.details;
            st.ka.final_output_on = logical(d.output_on);
            st.ka.final_vout = d.vout;
            st.ka.final_iout = d.iout;
        end
    end

    r = struct();
    r.id_d = id_d;
    r.id_d_2ph = ia;
    r.vd_mv = vd_mv;
    r.zero_offset = off;
    r.raw_zero_codes = [mean(double(T.code_a(1:100))), ...
                        mean(double(T.code_b(1:100))), ...
                        mean(double(T.code_c(1:100)))];
    r.raw_kcl_mA = raw_kcl_mA;
    r.raw_kcl_max_mA = max(abs(raw_kcl_mA));
    r.raw_kcl_rms_mA = sqrt(mean(raw_kcl_mA(201:960).^2));
    r.common_mode_spikes = sum(abs(raw_kcl_mA) > 25.0);
    r.status = st;
    r.metrics = compute_metrics(id_d, vd_mv, c, P);
end

function v = get_num(txt, pat)
    tok = regexp(txt, pat, 'tokens', 'once');
    if isempty(tok), v = NaN; else, v = str2double(tok{1}); end
end

function m = compute_metrics(y_raw, vd_mv, c, P)
    Ts = P.Ts;
    if c.noise_run
        ss = (200:959) + 1; % MATLAB 1-based indices for 0-based ticks 200..959
        yc = y_raw;
        if c.lpf_en
            yc = apply_lpf(y_raw, P.alpha_lpf);
        end
        m.rise_time_ms = NaN;
        m.t80_ms = NaN;
        m.overshoot_pct = NaN;
        m.undershoot_mA = NaN;
        m.recovery_ms = NaN;
        m.rise_time_basis = 'n/a';
        m.steady_error_mA = mean(y_raw(ss)) * 1e3;
        m.id_rms_raw_mA = std(y_raw(ss)) * 1e3;
        m.id_rms_ctrl_mA = std(yc(ss)) * 1e3;
        m.vd_mean_mV = mean(vd_mv(ss));
        m.vd_rms_mV = std(vd_mv(ss));
        return;
    end
    y = y_raw(101:181); % ticks 100..180 (0..4 ms after step; clean of sparse CM spikes)
    tgt = c.target_A;
    ymax = max(y);
    if ymax >= 0.9 * tgt
        basis = tgt;
        m.rise_time_basis = 'target';
    else
        basis = mean(y_raw(301:400)); % plateau over ticks 300..399
        m.rise_time_basis = 'plateau';
    end
    i10 = crossing_idx(y, 0.10 * basis);
    i90 = crossing_idx(y, 0.90 * basis);
    i80 = crossing_idx(y, 0.80 * basis);
    m.rise_time_ms = (i90 - i10) * Ts * 1e3;
    m.t80_ms = i80 * Ts * 1e3;
    m.overshoot_pct = max(0.0, (ymax - tgt) / tgt * 100.0);
    ss = 301:400; % ticks 300..399 (15..20 ms, settled & glitch-free)
    m.steady_error_mA = (mean(y_raw(ss)) - tgt) * 1e3;
    yc = y_raw;
    if c.lpf_en
        yc = apply_lpf(y_raw, P.alpha_lpf);
    end
    m.id_rms_raw_mA = std(y_raw(ss)) * 1e3;
    m.id_rms_ctrl_mA = std(yc(ss)) * 1e3;
    m.vd_mean_mV = mean(vd_mv(ss));
    m.vd_rms_mV = std(vd_mv(ss));
    if c.sat_run
        post = y_raw(501:700); % ticks 500..699
        m.undershoot_mA = max(0.0, -min(post)) * 1e3;
        m.recovery_ms = recovery_time_ms(y_raw, 500, 0.02 * abs(tgt), Ts);
    else
        m.undershoot_mA = NaN;
        m.recovery_ms = NaN;
    end
end

function idx = crossing_idx(y, level)
    i = find(y >= level, 1, 'first');
    if isempty(i)
        idx = NaN;
    elseif i == 1
        idx = 0.0;
    else
        y1 = y(i-1); y2 = y(i);
        if abs(y2 - y1) < 1e-12
            idx = i - 2;
        else
            idx = (i - 2) + (level - y1) / (y2 - y1);
        end
    end
end

function rec_ms = recovery_time_ms(y, fall_tick, band, Ts)
    yseg = y((fall_tick:numel(y)-1) + 1); % ticks fall_tick..959
    outside = find(abs(yseg) > band);
    if isempty(outside)
        rec_ms = 0.0;
    elseif outside(end) == numel(yseg)
        rec_ms = (numel(yseg) - 1) * Ts * 1e3;
    else
        rec_ms = outside(end) * Ts * 1e3;
    end
end

function yf = apply_lpf(x, alpha)
    yf = zeros(size(x));
    s = 0.0;
    for k = 1:numel(x)
        s = s + alpha * (x(k) - s);
        yf(k) = s;
    end
end

% =========================================================================
function patch_model_in_memory(model)
    % 1) Ref_Generator: add Id_Step2 + Sum_IdRef for a 0 -> target -> 0 pulse.
    ref = [model '/Ref_Generator'];
    if isempty(find_system(ref, 'SearchDepth', 1, 'Name', 'Id_Step2'))
        add_block('simulink/Sources/Step', [ref '/Id_Step2'], ...
            'Time', 'id_step2_time', 'Before', '0', 'After', 'id_step2_delta', ...
            'SampleTime', 'Ts', 'Position', [40 150 100 180]);
        add_block('simulink/Math Operations/Sum', [ref '/Sum_IdRef'], ...
            'Inputs', '++', 'Position', [150 100 180 150]);
        delete_line(ref, 'Id_Step/1', 'id_ref/1');
        add_line(ref, 'Id_Step/1', 'Sum_IdRef/1');
        add_line(ref, 'Id_Step2/1', 'Sum_IdRef/2');
        add_line(ref, 'Sum_IdRef/1', 'id_ref/1');
    end

    % 2) Controller: add plan-A unidirectional clamp AW branch (d and q axes).
    sub = [model '/Current_Controller_20kHz'];
    if isempty(find_system(sub, 'SearchDepth', 1, 'Name', 'PA_SwMode_d'))
        patch_planA_axis(sub, 'd', 'Sum_Vd_Unclamped/1', 'Voltage_Circle_Clamp/1', ...
            'BackCalc_d/1', 'IntState_d/1', 'Switch_AW_d/1');
        patch_planA_axis(sub, 'q', 'Sum_Vq_Unclamped/1', 'Voltage_Circle_Clamp/2', ...
            'BackCalc_q/1', 'IntState_q/1', 'Switch_AW_q/1');
    end
end

function patch_planA_axis(sub, ax, v_unclamped, v_clamped, backcalc, intstate, switch_aw)
    sfx = ['_' ax];
    add_block('simulink/Sources/Constant', [sub '/PA_Const0' sfx], ...
        'Value', '0', 'Position', [20 500 50 520]);
    add_block('simulink/Sources/Constant', [sub '/PA_ConstMode' sfx], ...
        'Value', 'planA_en', 'Position', [20 540 50 560]);

    add_block('simulink/Math Operations/MinMax', [sub '/PA_MinFloor' sfx], ...
        'Function', 'min', 'Inputs', '2', 'Position', [120 420 150 460]);
    add_block('simulink/Math Operations/MinMax', [sub '/PA_MaxBackFloor' sfx], ...
        'Function', 'max', 'Inputs', '2', 'Position', [200 420 230 460]);
    add_block('simulink/Math Operations/MinMax', [sub '/PA_MaxCeil' sfx], ...
        'Function', 'max', 'Inputs', '2', 'Position', [120 480 150 520]);
    add_block('simulink/Math Operations/MinMax', [sub '/PA_MinBackCeil' sfx], ...
        'Function', 'min', 'Inputs', '2', 'Position', [200 480 230 520]);

    add_block('simulink/Math Operations/Sum', [sub '/PA_Diff' sfx], ...
        'Inputs', '+-', 'Position', [120 580 150 610]);
    add_block('simulink/Logic and Bit Operations/Relational Operator', [sub '/PA_Pos' sfx], ...
        'Operator', '>', 'Position', [200 570 240 595]);
    add_block('simulink/Logic and Bit Operations/Relational Operator', [sub '/PA_Neg' sfx], ...
        'Operator', '<', 'Position', [200 605 240 630]);

    add_block('simulink/Signal Routing/Switch', [sub '/PA_SwPos' sfx], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5', 'Position', [290 420 330 470]);
    add_block('simulink/Signal Routing/Switch', [sub '/PA_SwBoth' sfx], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5', 'Position', [360 420 400 470]);
    add_block('simulink/Signal Routing/Switch', [sub '/PA_SwMode' sfx], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5', 'Position', [430 420 470 470]);

    add_line(sub, intstate, ['PA_MinFloor' sfx '/1']);
    add_line(sub, ['PA_Const0' sfx '/1'], ['PA_MinFloor' sfx '/2']);
    add_line(sub, backcalc, ['PA_MaxBackFloor' sfx '/1']);
    add_line(sub, ['PA_MinFloor' sfx '/1'], ['PA_MaxBackFloor' sfx '/2']);

    add_line(sub, intstate, ['PA_MaxCeil' sfx '/1']);
    add_line(sub, ['PA_Const0' sfx '/1'], ['PA_MaxCeil' sfx '/2']);
    add_line(sub, backcalc, ['PA_MinBackCeil' sfx '/1']);
    add_line(sub, ['PA_MaxCeil' sfx '/1'], ['PA_MinBackCeil' sfx '/2']);

    add_line(sub, v_unclamped, ['PA_Diff' sfx '/1']);
    add_line(sub, v_clamped, ['PA_Diff' sfx '/2']);
    add_line(sub, ['PA_Diff' sfx '/1'], ['PA_Pos' sfx '/1']);
    add_line(sub, ['PA_Const0' sfx '/1'], ['PA_Pos' sfx '/2']);
    add_line(sub, ['PA_Diff' sfx '/1'], ['PA_Neg' sfx '/1']);
    add_line(sub, ['PA_Const0' sfx '/1'], ['PA_Neg' sfx '/2']);

    add_line(sub, ['PA_MaxBackFloor' sfx '/1'], ['PA_SwPos' sfx '/1']);
    add_line(sub, ['PA_Pos' sfx '/1'], ['PA_SwPos' sfx '/2']);
    add_line(sub, backcalc, ['PA_SwPos' sfx '/3']);

    add_line(sub, ['PA_MinBackCeil' sfx '/1'], ['PA_SwBoth' sfx '/1']);
    add_line(sub, ['PA_Neg' sfx '/1'], ['PA_SwBoth' sfx '/2']);
    add_line(sub, ['PA_SwPos' sfx '/1'], ['PA_SwBoth' sfx '/3']);

    add_line(sub, ['PA_SwBoth' sfx '/1'], ['PA_SwMode' sfx '/1']);
    add_line(sub, ['PA_ConstMode' sfx '/1'], ['PA_SwMode' sfx '/2']);
    add_line(sub, switch_aw, ['PA_SwMode' sfx '/3']);

    delete_line(sub, switch_aw, intstate);
    add_line(sub, ['PA_SwMode' sfx '/1'], intstate);
end

% =========================================================================
function s = run_sim_case(model, P, c, noise_en, quant_en, dt_en, delay_half_ticks, dummy)
    % dummy kept for call-site clarity; unused
    if nargin < 8, dummy = 0; end %#ok<NASGU>
    Ts = P.Ts;
    Vmax = (2.0 * P.D_max - 1.0) / sqrt(3.0) * c.vbus_V;
    assignin('base', 'Ts', Ts);
    assignin('base', 'kp_d', P.Ld * c.wc_rad_s);
    assignin('base', 'ki_d', P.R * c.wc_rad_s);
    assignin('base', 'kp_q', P.Lq * c.wc_rad_s);
    assignin('base', 'ki_q', P.R * c.wc_rad_s);
    assignin('base', 'Ld_nom', P.Ld);
    assignin('base', 'Lq_nom', P.Lq);
    assignin('base', 'flux_nom', P.flux);
    assignin('base', 'V_max', Vmax);
    assignin('base', 'dec_en', 1.0);
    assignin('base', 'bemf_en', 1.0);
    assignin('base', 'aw_en', 1.0);
    assignin('base', 'planA_en', double(c.old_aw == 0));
    assignin('base', 'cvcr_en', 0.0);
    assignin('base', 'pwm_delay_half_ticks', delay_half_ticks);
    assignin('base', 'lpf_en', double(c.lpf_en));
    assignin('base', 'omega_e_val', 0.0);
    assignin('base', 'noise_en', double(noise_en));
    assignin('base', 'quant_en', double(quant_en));
    assignin('base', 'dt_en', double(dt_en));
    assignin('base', 'adc_sigma_A', P.adc_sigma_A);
    assignin('base', 'sox_lsb', P.SOX_A_per_LSB);
    assignin('base', 'alpha_lpf', P.alpha_lpf);
    assignin('base', 'V_dt_dq', (4.0 / pi) * (P.deadtime_s / Ts) * c.vbus_V);
    assignin('base', 'i_dt_smooth', P.i_dt_smooth);
    assignin('base', 'R_act', P.R);
    assignin('base', 'Ld_act', P.Ld);
    assignin('base', 'Lq_act', P.Lq);
    assignin('base', 'flux_act', P.flux);
    assignin('base', 'id_step_val', c.target_A);
    assignin('base', 'id_step_time', 0.005);
    assignin('base', 'id_step2_delta', -c.target_A);
    assignin('base', 'id_step2_time', 0.025);
    assignin('base', 'iq_step1_val', 0.0);
    assignin('base', 'iq_step1_time', 0.005);
    assignin('base', 'iq_step2_delta', 0.0);
    assignin('base', 'iq_step2_time', 0.025);
    assignin('base', 't_stop', 0.048);

    out = sim(model);
    t = out.get('tout');
    log = out.get('sim_log');
    dt = Ts / 20.0;
    idx = round((0:959)' * Ts / dt) + 1;
    assert(max(idx) <= numel(t), 'sim log too short: %d', numel(t));
    assert(max(abs(t(idx) - (0:959)' * Ts)) < 1e-9, 'sim time grid misaligned');
    s = struct();
    s.t = (0:959)' * Ts;
    s.id_ref = log(idx, 1);
    s.id_true = log(idx, 3);
    s.id_meas = log(idx, 5);
    s.vd_cmd = log(idx, 7);
    s.vq_cmd = log(idx, 8);
end

% =========================================================================
function plot_fig5(out_dir, P, cfg, real, sim, delay_results, delay_names)
    f = figure(201);
    set(f, 'Visible', 'on', 'Name', 'Fig5: Sim-to-Real Small-Signal Step & 1.5Ts Delay', ...
        'Position', [60 60 1320 860], 'Color', 'w');
    clf(f);
    tl = tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, 'C2208 Small-Signal Step (0 \rightarrow 0.10 A, 24 V): Real vs Simulink 1.5 Ts & Delay Sensitivity', ...
        'FontSize', 13, 'FontWeight', 'bold');

    names = {'g1_small_s0', 'g1_small_s2', 'g1_small_s1b_lpf'};
    titles = {'(a) S0 1000 rad/s (159 Hz)', ...
              '(b) S2 6710 rad/s (1068 Hz)', ...
              '(c) S1b\_LPF 2670 rad/s (425 Hz) + 1.5 kHz LPF'};
    for k = 1:3
        nexttile(k); hold on; grid on;
        nm = names{k};
        r = real.(nm); s = sim.(nm);
        t_ms = ((0:959)' - 100) * P.Ts * 1e3;
        plot(t_ms, r.id_d, 'b-', 'LineWidth', 1.6, ...
            'DisplayName', sprintf('Real (tr=%.3f ms, OS=%.2f%%)', r.metrics.rise_time_ms, r.metrics.overshoot_pct));
        plot(t_ms, s.id_true, 'r--', 'LineWidth', 1.8, ...
            'DisplayName', sprintf('Simulink 1.5Ts (tr=%.3f ms, OS=%.2f%%)', s.metrics.rise_time_ms, s.metrics.overshoot_pct));
        yline(0.10, 'k:', 'Ref 0.10 A', 'HandleVisibility', 'off');
        xlim([-0.5 8.0]); ylim([-0.02 0.17]);
        xlabel('Time from Step [ms]'); ylabel('i_d [A]');
        title(titles{k});
        legend('Location', 'southeast', 'FontSize', 8);
    end

    % (d) delay sensitivity on S2 small step
    nexttile(4); hold on; grid on;
    nm = 'g1_small_s2';
    r = real.(nm);
    t_ms = ((0:959)' - 100) * P.Ts * 1e3;
    plot(t_ms, r.id_d, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Real measured');
    styles = {'m:', 'r--', 'g-.', 'c-'};
    for j = 1:4
        dn = delay_names{j};
        dr = delay_results.(dn);
        % Re-run values are stored in delay_results only as metrics; re-simulate for plot.
        c_s2 = cfg.(nm);
        delay_half_ticks = [1 2 3 4];
        sd = run_sim_case('wk4310h_current_loop', P, c_s2, 0, 0, 0, delay_half_ticks(j), 0);
        plot(t_ms, sd.id_true, styles{j}, 'LineWidth', 1.7, ...
            'DisplayName', sprintf('%.1f Ts (RMSE=%.2f mA)', dr.delay_Ts, dr.metrics.rmse_mA));
    end
    xlim([-0.5 3.5]); ylim([-0.04 0.17]);
    xlabel('Time from Step [ms]'); ylabel('i_d [A]');
    title(sprintf('(d) Delay Sensitivity: Best fit = %.1f Ts', delay_results.best_delay_Ts));
    legend('Location', 'southeast', 'FontSize', 7.5, 'NumColumns', 2);
    drawnow;
    exportgraphics(f, fullfile(out_dir, 'fig5_sim2real_small_step_delay.png'), 'Resolution', 220);
end

% =========================================================================
function plot_fig6(out_dir, P, cfg, real, sim)
    f = figure(202);
    set(f, 'Visible', 'on', 'Name', 'Fig6: Sim-to-Real Large-Signal Saturation & Plan-A AW', ...
        'Position', [80 40 1320 980], 'Color', 'w');
    clf(f);
    tl = tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, 'C2208 Large-Signal Step (14 V, V_{max}=4.850 V): Speed Inversion & Plan-A Anti-Windup', ...
        'FontSize', 13, 'FontWeight', 'bold');

    % --- (1,1) 0.45 A i_d: S2_600 vs S3b old vs S3b PlanA ---
    nexttile(1); hold on; grid on;
    lg = {'g2_large_s2_600', 'g2_large_s3b_old_aw', 'g2_large_s3b_planA_aw'};
    cols = {[0.0 0.45 0.74], [0.85 0.33 0.10], [0.47 0.67 0.19]};
    lbls = {'S2_600', 'S3b old AW', 'S3b Plan-A'};
    t_ms = ((0:959)' - 100) * P.Ts * 1e3;
    for k = 1:3
        nm = lg{k}; r = real.(nm); s = sim.(nm);
        plot(t_ms, r.id_d, '-', 'Color', cols{k}, 'LineWidth', 1.8, ...
            'DisplayName', sprintf('%s Real (tr=%.3f ms)', strrep(lbls{k},'_','\_'), r.metrics.rise_time_ms));
        plot(t_ms, s.id_true, '--', 'Color', cols{k}, 'LineWidth', 1.5, ...
            'DisplayName', sprintf('%s Sim (tr=%.3f ms)', strrep(lbls{k},'_','\_'), s.metrics.rise_time_ms));
    end
    yline(0.45, 'k:', 'Ref 0.45 A', 'HandleVisibility', 'off');
    xlim([-0.5 8.0]); ylim([-0.03 0.52]);
    xlabel('Time from Step [ms]'); ylabel('i_d [A]');
    title('(a) 0 \rightarrow 0.45 A: S2\_600 vs S3b Old AW vs Plan-A (Real + Simulink)');
    legend('Location', 'southeast', 'FontSize', 7.5, 'NumColumns', 2);

    % --- (1,2) 0.45 A v_d ---
    nexttile(2); hold on; grid on;
    for k = 1:3
        nm = lg{k}; r = real.(nm); s = sim.(nm);
        plot(t_ms, r.vd_mv * 1e-3, '-', 'Color', cols{k}, 'LineWidth', 1.8, ...
            'DisplayName', sprintf('%s Real v_d', strrep(lbls{k},'_','\_')));
        plot(t_ms, s.vd_cmd, '--', 'Color', cols{k}, 'LineWidth', 1.5, ...
            'DisplayName', sprintf('%s Sim v_d', strrep(lbls{k},'_','\_')));
    end
    yline(P.Vmax_14, 'r:', sprintf('V_{max}=%.3f V', P.Vmax_14), 'HandleVisibility', 'off');
    xlim([-0.5 8.0]); ylim([-0.5 5.2]);
    xlabel('Time from Step [ms]'); ylabel('v_d [V]');
    title('(b) 0 \rightarrow 0.45 A: v_d Command & V_{max} Clamp');
    legend('Location', 'southeast', 'FontSize', 7.5, 'NumColumns', 2);

    % --- (2,1) 0.60 A full pulse i_d ---
    nexttile(3); hold on; grid on;
    sat_names = {'g2_sat_s2_old_aw', 'g2_sat_s2_planA_aw'};
    sat_lbls = {'S2 old AW', 'S2 Plan-A'};
    sat_cols = {[0.85 0.33 0.10], [0.47 0.67 0.19]};
    t_full = (0:959)' * P.Ts * 1e3;
    for k = 1:2
        nm = sat_names{k}; r = real.(nm); s = sim.(nm);
        plot(t_full, r.id_d, '-', 'Color', sat_cols{k}, 'LineWidth', 1.8, ...
            'DisplayName', sprintf('%s Real', strrep(sat_lbls{k},'_','\_')));
        plot(t_full, s.id_true, '--', 'Color', sat_cols{k}, 'LineWidth', 1.5, ...
            'DisplayName', sprintf('%s Sim', strrep(sat_lbls{k},'_','\_')));
    end
    yline(0.60, 'k:', 'Ref 0.60 A', 'HandleVisibility', 'off');
    yline(P.Vmax_14 / P.R, 'm:', sprintf('I_{sat}=V_{max}/R=%.3f A', P.Vmax_14/P.R), 'HandleVisibility', 'off');
    xlim([0 46]); ylim([-0.22 0.68]);
    xlabel('Time [ms]'); ylabel('i_d [A]');
    title('(c) 0 \rightarrow 0.60 A \rightarrow 0 A Full Pulse (Real + Simulink)');
    legend('Location', 'southeast', 'FontSize', 8, 'NumColumns', 2);

    % --- (2,2) 0.60 A desaturation zoom ---
    nexttile(4); hold on; grid on;
    for k = 1:2
        nm = sat_names{k}; r = real.(nm); s = sim.(nm);
        plot(t_full, r.id_d, '-', 'Color', sat_cols{k}, 'LineWidth', 1.8, ...
            'DisplayName', sprintf('%s Real (dip=%.1f mA)', strrep(sat_lbls{k},'_','\_'), r.metrics.undershoot_mA));
        plot(t_full, s.id_true, '--', 'Color', sat_cols{k}, 'LineWidth', 1.5, ...
            'DisplayName', sprintf('%s Sim (dip=%.1f mA)', strrep(sat_lbls{k},'_','\_'), s.metrics.undershoot_mA));
    end
    xline(25, 'k:', 'Fall edge', 'HandleVisibility', 'off');
    xlim([20 27]); ylim([-0.22 0.10]);
    xlabel('Time [ms]'); ylabel('i_d [A]');
    title('(d) Desaturation Undershoot Zoom (0.60 \rightarrow 0 A)');
    legend('Location', 'southeast', 'FontSize', 7.8);

    % --- (3,1) rise/t80 bar chart ---
    nexttile(5); hold on; grid on;
    tr_real = [real.g2_large_s2_600.metrics.rise_time_ms, ...
               real.g2_large_s3b_old_aw.metrics.rise_time_ms, ...
               real.g2_large_s3b_planA_aw.metrics.rise_time_ms];
    tr_sim = [sim.g2_large_s2_600.metrics.rise_time_ms, ...
              sim.g2_large_s3b_old_aw.metrics.rise_time_ms, ...
              sim.g2_large_s3b_planA_aw.metrics.rise_time_ms];
    t80_real = [real.g2_large_s2_600.metrics.t80_ms, ...
                real.g2_large_s3b_old_aw.metrics.t80_ms, ...
                real.g2_large_s3b_planA_aw.metrics.t80_ms];
    t80_sim = [sim.g2_large_s2_600.metrics.t80_ms, ...
               sim.g2_large_s3b_old_aw.metrics.t80_ms, ...
               sim.g2_large_s3b_planA_aw.metrics.t80_ms];
    x = 1:3;
    bar(x - 0.18, tr_real, 0.35, 'FaceColor', [0.2 0.5 0.85], 'DisplayName', '10-90% tr Real');
    bar(x,        tr_sim,  0.35, 'FaceColor', [0.55 0.75 0.95], 'DisplayName', '10-90% tr Sim');
    bar(x + 0.18, t80_real, 0.35, 'FaceColor', [0.9 0.45 0.2], 'DisplayName', 't_{80%} Real');
    bar(x + 0.36, t80_sim,  0.35, 'FaceColor', [0.98 0.75 0.55], 'DisplayName', 't_{80%} Sim');
    set(gca, 'XTick', x, 'XTickLabel', {'S2_600', 'S3b old AW', 'S3b Plan-A'}, ...
        'TickLabelInterpreter', 'none');
    ylabel('Time [ms]'); title('(e) Large-Signal Speed: 10-90% Rise & Time-to-80%');
    legend('Location', 'northwest', 'FontSize', 7.5);
    ylim([0 0.75]);

    % --- (3,2) undershoot/recovery bar chart ---
    nexttile(6); hold on; grid on;
    dip_real = [real.g2_sat_s2_old_aw.metrics.undershoot_mA, ...
                real.g2_sat_s2_planA_aw.metrics.undershoot_mA];
    dip_sim = [sim.g2_sat_s2_old_aw.metrics.undershoot_mA, ...
               sim.g2_sat_s2_planA_aw.metrics.undershoot_mA];
    rec_real = [real.g2_sat_s2_old_aw.metrics.recovery_ms, ...
                real.g2_sat_s2_planA_aw.metrics.recovery_ms];
    rec_sim = [sim.g2_sat_s2_old_aw.metrics.recovery_ms, ...
               sim.g2_sat_s2_planA_aw.metrics.recovery_ms];
    x2 = 1:2;
    yyaxis left;
    bar(x2 - 0.18, dip_real, 0.30, 'FaceColor', [0.85 0.33 0.10], 'DisplayName', 'Undershoot Real');
    bar(x2,        dip_sim,  0.30, 'FaceColor', [0.98 0.70 0.55], 'DisplayName', 'Undershoot Sim');
    ylabel('Desaturation Undershoot [mA]');
    yyaxis right;
    bar(x2 + 0.18, rec_real, 0.30, 'FaceColor', [0.2 0.5 0.85], 'DisplayName', 'Recovery Real');
    bar(x2 + 0.36, rec_sim,  0.30, 'FaceColor', [0.55 0.75 0.95], 'DisplayName', 'Recovery Sim');
    ylabel('Recovery to |i_d| < 2% [ms]');
    set(gca, 'XTick', x2, 'XTickLabel', {'S2 old AW', 'S2 Plan-A'}, ...
        'TickLabelInterpreter', 'none');
    title('(f) Saturated Desaturation Undershoot & Recovery');
    legend('Location', 'northwest', 'FontSize', 7.5);
    drawnow;
    exportgraphics(f, fullfile(out_dir, 'fig6_sim2real_large_step_aw.png'), 'Resolution', 220);
end

% =========================================================================
function plot_fig7(out_dir, P, cfg, real, sim)
    f = figure(203);
    set(f, 'Visible', 'on', 'Name', 'Fig7: Sim-to-Real Locked-Rotor Steady Noise RMS', ...
        'Position', [100 60 1320 900], 'Color', 'w');
    clf(f);
    tl = tiledlayout(3, 3, 'Padding', 'compact', 'TileSpacing', 'compact');
    title(tl, 'C2208 Locked-Rotor 0 A Steady Noise (24 V): Real vs Simulink (sigma=3 mA + 12-bit + 200 ns)', ...
        'FontSize', 13, 'FontWeight', 'bold');

    names = {'g3_noise_s0', 'g3_noise_s2', 'g3_noise_s1b_lpf'};
    lbls = {'S0 (159 Hz)', 'S2 (1068 Hz)', 'S1b_LPF (425 Hz + LPF)'};
    t_ms = (0:959)' * P.Ts * 1e3;

    for k = 1:3
        nm = names{k}; r = real.(nm); s = sim.(nm);
        yc = r.id_d;
        if cfg.(nm).lpf_en
            yc = apply_lpf(r.id_d, P.alpha_lpf);
        end
        yl = 20;
        if k > 1
            yl = 10;
        end
        % Waveform row
        nexttile(k); hold on; grid on;
        plot(t_ms, yc * 1e3, 'b-', 'LineWidth', 1.2, 'DisplayName', 'Real (controller feedback)');
        plot(t_ms, s.id_meas * 1e3, 'r-', 'LineWidth', 1.0, 'DisplayName', 'Simulink id\_meas');
        xlim([10 30]); ylim([-yl yl]);
        xlabel('Time [ms]'); ylabel('i_d [mA]');
        title(sprintf('(%c) %s Steady Waveform', 'a'+k-1, strrep(lbls{k},'_','\_')));
        legend('Location', 'northeast', 'FontSize', 7.5);

        % Histogram row
        nexttile(k+3); hold on; grid on;
        edges = -yl:2:yl;
        histogram(yc * 1e3, edges, 'Normalization', 'pdf', 'FaceColor', [0.2 0.5 0.85], 'FaceAlpha', 0.45, 'DisplayName', 'Real');
        histogram(s.id_meas * 1e3, edges, 'Normalization', 'pdf', 'FaceColor', [0.85 0.33 0.10], 'FaceAlpha', 0.40, 'DisplayName', 'Simulink');
        xlabel('i_d [mA]'); ylabel('PDF');
        title(sprintf('(%c) %s i_d Histogram', 'd'+k-1, strrep(lbls{k},'_','\_')));
        legend('Location', 'northeast', 'FontSize', 7.5);
    end

    % Row 3: RMS bars + v_d waveform
    rms_i_real = [real.g3_noise_s0.metrics.id_rms_ctrl_mA, ...
                  real.g3_noise_s2.metrics.id_rms_ctrl_mA, ...
                  real.g3_noise_s1b_lpf.metrics.id_rms_ctrl_mA];
    rms_i_sim = [sim.g3_noise_s0.metrics.id_rms_ctrl_mA, ...
                 sim.g3_noise_s2.metrics.id_rms_ctrl_mA, ...
                 sim.g3_noise_s1b_lpf.metrics.id_rms_ctrl_mA];
    rms_v_real = [real.g3_noise_s0.metrics.vd_rms_mV, ...
                  real.g3_noise_s2.metrics.vd_rms_mV, ...
                  real.g3_noise_s1b_lpf.metrics.vd_rms_mV];
    rms_v_sim = [sim.g3_noise_s0.metrics.vd_rms_mV, ...
                 sim.g3_noise_s2.metrics.vd_rms_mV, ...
                 sim.g3_noise_s1b_lpf.metrics.vd_rms_mV];

    nexttile(7); hold on; grid on;
    x = 1:3;
    bar(x - 0.18, rms_i_real, 0.35, 'FaceColor', [0.2 0.5 0.85], 'DisplayName', 'Real');
    bar(x + 0.18, rms_i_sim, 0.35, 'FaceColor', [0.85 0.33 0.10], 'DisplayName', 'Simulink');
    set(gca, 'XTick', x, 'XTickLabel', {'S0', 'S2', 'S1b_LPF'}, ...
        'TickLabelInterpreter', 'none');
    ylabel('i_d RMS [mA]'); title('(g) Controller-Feedback i_d RMS');
    legend('Location', 'northwest', 'FontSize', 7.5);

    nexttile(8); hold on; grid on;
    bar(x - 0.18, rms_v_real, 0.35, 'FaceColor', [0.2 0.5 0.85], 'DisplayName', 'Real');
    bar(x + 0.18, rms_v_sim, 0.35, 'FaceColor', [0.85 0.33 0.10], 'DisplayName', 'Simulink');
    set(gca, 'XTick', x, 'XTickLabel', {'S0', 'S2', 'S1b_LPF'}, ...
        'TickLabelInterpreter', 'none');
    ylabel('v_d RMS [mV]'); title('(h) v_d Command RMS');
    legend('Location', 'northwest', 'FontSize', 7.5);

    nexttile(9); hold on; grid on;
    nm = 'g3_noise_s2';
    plot(t_ms, real.(nm).vd_mv, 'b-', 'LineWidth', 1.2, 'DisplayName', 'Real v_d');
    plot(t_ms, sim.(nm).vd_cmd * 1e3, 'r-', 'LineWidth', 1.0, 'DisplayName', 'Simulink v_d');
    xlim([10 30]); ylim([-100 100]);
    xlabel('Time [ms]'); ylabel('v_d [mV]');
    title('(i) S2 v_d Noise Waveform');
    legend('Location', 'northeast', 'FontSize', 7.5);
    drawnow;
    exportgraphics(f, fullfile(out_dir, 'fig7_sim2real_steady_noise.png'), 'Resolution', 220);
end
