%RUN_SWITCH_CASES Run the switching-level model and export 12 B trace CSVs.
%
%   Case 1  nominal linear point   : 0.9 A / 200 rpm / 0.16 s -> golden CSV
%   Case 2  high-modulation point  : 0.9 A / 400 rpm / 0.08 s -> golden CSV
%   Case 3  microsecond zoom       : 0.9 A / 200 rpm / 0.5 ms -> plot data
%
%   Every run reloads the model so MATLAB Function persistent states start
%   clean.  CSV rows are 5 non-negative integers with LF endings:
%   tick,code_a,code_b,code_c,flags.

sim_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(sim_root, 'scripts'));
cfg = init_params();
mdl = 'sim_p0_switch_drive';
model_path = fullfile(cfg.model_dir, [mdl '.slx']);
if ~isfolder(cfg.golden_dir), mkdir(cfg.golden_dir); end
if ~isfolder(cfg.out_dir), mkdir(cfg.out_dir); end

S = [1.03, 0.975, 1.0];
off = [0, 0, 0];
sigma = 0.003;
seed = 12345;

% ---- Case 1 ---------------------------------------------------------------
sc1.stop_time = 0.16; sc1.speed_rpm = 200; sc1.iq_ref = 0.9; sc1.id_ref = 0;
sc1.S = S; sc1.off = off; sc1.sigma = sigma; sc1.seed = seed;
t0 = tic; [t1, v1, z1] = run_case(cfg, mdl, model_path, sc1); %#ok<ASGLU>
fprintf('CASE1 runtime=%.1f s\n', toc(t0));
csv1 = fullfile(cfg.golden_dir, 'trace_switch_nominal.csv');
write_trace_csv(csv1, v1);
fprintf('CASE1 csv=%s rows=%d\n', csv1, size(v1, 1));

m1 = steady_metrics(v1, cfg, 1000, sc1.speed_rpm);
fprintf(['CASE1 iq=%.4f A id=%.4f A dipk_pk=%.4f A iq_pp=%.4f A ' ...
    'win3=%.3f sample_rms=%.2f mA sample_max=%.2f mA ' ...
    'sample_rms_gainnorm=%.2f mA sample_max_gainnorm=%.2f mA\n'], ...
    m1.iq, m1.id, m1.dipk_pk, m1.iq_pp, m1.win3, ...
    m1.sample_rms_ma, m1.sample_max_ma, m1.sample_rms_norm_ma, m1.sample_max_norm_ma);

tls = tls_window_estimate(v1, cfg, 1.0 ./ S);
fprintf('CASE1 tls windows=%d est=[%.5f %.5f %.5f] want=[%.5f %.5f %.5f]\n', ...
    tls.n_windows, tls.median(1), tls.median(2), tls.median(3), ...
    tls.expected(1), tls.expected(2), tls.expected(3));

% ---- Case 2 ---------------------------------------------------------------
sc2.stop_time = 0.08; sc2.speed_rpm = 400; sc2.iq_ref = 0.9; sc2.id_ref = 0;
sc2.S = S; sc2.off = off; sc2.sigma = sigma; sc2.seed = seed;
t0 = tic; [t2, v2, z2] = run_case(cfg, mdl, model_path, sc2); %#ok<ASGLU>
fprintf('CASE2 runtime=%.1f s\n', toc(t0));
csv2 = fullfile(cfg.golden_dir, 'trace_switch_high_mod.csv');
write_trace_csv(csv2, v2);
fprintf('CASE2 csv=%s rows=%d\n', csv2, size(v2, 1));

m2 = steady_metrics(v2, cfg, 800, sc2.speed_rpm);
fprintf(['CASE2 iq=%.4f A id=%.4f A maxduty=%.4f clip=%.3f win3=%.3f ' ...
    'win2=%.3f win1=%.3f invalid=%.3f thd=%.3f dipk_pk=%.4f A\n'], ...
    m2.iq, m2.id, m2.max_duty, m2.clip_frac, m2.win3, m2.win2, m2.win1, ...
    m2.win_invalid, m2.distortion, m2.dipk_pk);

% ---- TLS sanity auxiliary point -------------------------------------------
% The 200 rpm / 0.9 A point sits at 94 % of the voltage circle, and the real
% 500 ns deadtime pushes the peak duty above the 0.75 calibration gate, so the
% nominal CSV has no steady 3-of-3 windows.  This auxiliary run finds the
% feasible calibration corner (one electrical cycle per 256-sample window with
% lambda1 > 0.04 A^2) and proves the gain estimator on clean physics.
sca.stop_time = 0.10; sca.speed_rpm = 320; sca.iq_ref = 0.20; sca.id_ref = 0;
sca.S = S; sca.off = off; sca.sigma = 0.0; sca.seed = seed;
t0 = tic; [ta, va, za] = run_case(cfg, mdl, model_path, sca); %#ok<ASGLU>
fprintf('AUXTLS runtime=%.1f s\n', toc(t0));
ma = steady_metrics(va, cfg, 400, sca.speed_rpm);
tlsa = tls_window_estimate(va, cfg, 1.0 ./ S);
fprintf('AUXTLS iq=%.4f A maxduty=%.4f win3=%.3f windows=%d est=[%.5f %.5f %.5f] want=[%.5f %.5f %.5f]\n', ...
    ma.iq, ma.max_duty, ma.win3, tlsa.n_windows, tlsa.median(1), tlsa.median(2), ...
    tlsa.median(3), tlsa.expected(1), tlsa.expected(2), tlsa.expected(3));

% ---- Case 3 ---------------------------------------------------------------
sc3.stop_time = 0.5e-3; sc3.speed_rpm = 200; sc3.iq_ref = 0.9; sc3.id_ref = 0;
sc3.S = S; sc3.off = off; sc3.sigma = 0.0; sc3.seed = seed;
t0 = tic; [t3, v3, z3] = run_case(cfg, mdl, model_path, sc3);
fprintf('CASE3 runtime=%.1f s\n', toc(t0));
save(fullfile(cfg.out_dir, 'zoom_case3.mat'), 't3', 'z3', 'v3');
fprintf('CASE3 zoom=%d samples trace_rows=%d\n', size(z3, 1), size(v3, 1));

% Deadtime: both gate signals low for exactly 500 ns on every edge.
dt_ns = measured_deadtime_ns(t3, z3);
fprintf('CASE3 deadtime=%.0f ns (expect %.0f ns)\n', dt_ns, ...
    cfg.json.pwm_deadtime_ns);

% ---- CSV format self-check ------------------------------------------------
check_csv(csv1, 3200);
check_csv(csv2, 1600);
fprintf('RUN PASS\n');

% ==========================================================================
function [t, v, z] = run_case(cfg, mdl, model_path, sc)
if bdIsLoaded(mdl), close_system(mdl, 0); end
publish_workspace(cfg, sc);
load_system(model_path);
set_param(mdl, 'StopTime', 'par_stop_time');
out = sim(mdl);
t = out.tout(:);
tl = out.get('trace_log');
v = squeeze(tl.signals.values).';
if size(v, 2) ~= 22, v = v.'; end
% Drop the t=0 placeholder row: one row per completed PWM period.
v = v(2:end, :);
if nargout > 2
    zl = out.get('zoom_log');
    z = squeeze(zl.signals.values).';
    if size(z, 2) ~= 5, z = z.'; end
else
    z = [];
end
end

function write_trace_csv(path, v)
n = size(v, 1);
tick = (0:n - 1).';
M = [tick, round(v(:, 1)), round(v(:, 2)), round(v(:, 3)), round(v(:, 4))];
fid = fopen(path, 'wb');   % binary mode: '\n' stays LF on Windows
assert(fid > 0, 'cannot open %s', path);
fprintf(fid, 'tick,code_a,code_b,code_c,flags\n');
fprintf(fid, '%d,%d,%d,%d,%d\n', M.');
fclose(fid);
end

function check_csv(path, expected_rows)
txt = fileread(path);
assert(strncmp(txt, 'tick,code_a,code_b,code_c,flags', 30), 'bad header');
assert(~any(txt == char(13)), 'CSV contains CR (must be LF only)');
lines = regexp(txt, '\n', 'split');
lines = lines(~cellfun(@isempty, lines));
assert(numel(lines) == expected_rows + 1, 'CSV row count %d != %d', ...
    numel(lines) - 1, expected_rows);
for i = 2:numel(lines)
    f = strsplit(lines{i}, ',');
    assert(numel(f) == 5, 'row %d does not have 5 fields', i);
    val = str2double(f);
    assert(all(val >= 0) && all(val == round(val)), 'row %d not non-negative int', i);
    assert(val(2) <= 4095 && val(3) <= 4095 && val(4) <= 4095, 'code out of range');
end
fprintf('CSV %s OK (%d rows, LF)\n', path, expected_rows);
end

function m = steady_metrics(v, cfg, skip, rpm)
n = size(v, 1);
w = v(skip:n, :);
amps = cfg.json.sox_amps_per_lsb;
m.iq = mean(w(:, 9));
m.id = mean(w(:, 8));
m.dipk_pk = mean(w(:, 11) - w(:, 10));
m.iq_pp = mean(w(:, 19) - w(:, 18));
f = bitand(uint16(w(:, 4)), 7);
m.win3 = mean(f == 7);
m.win2 = mean(f == 3 | f == 5 | f == 6);
m.win1 = mean(f == 1 | f == 2 | f == 4);
m.win_invalid = mean(f == 0);
m.max_duty = max(max(w(:, 20:22)));
m.clip_frac = mean(max(w(:, 20:22), [], 2) >= cfg.json.d_max - 1e-6);
% Low-side sample vs the true period-average current.
code = w(:, 1:3);
samp = (code - cfg.json.adc_midscale_code) * amps;
err = samp - w(:, 5:7);
m.sample_rms_ma = 1000 * sqrt(mean(err(:) .^ 2));
m.sample_max_ma = 1000 * max(abs(err(:)));
% Remove the known analog gain to isolate the sampling-instant error.
S = [1.03, 0.975, 1.0];
err_n = samp ./ S - w(:, 5:7);
m.sample_rms_norm_ma = 1000 * sqrt(mean(err_n(:) .^ 2));
m.sample_max_norm_ma = 1000 * max(abs(err_n(:)));
% Residual distortion of phase A around the fundamental.
f_e = rpm / 60 * cfg.json.pole_pairs;
m.distortion = thd_estimate(w(:, 5), cfg, f_e);
end

function d = thd_estimate(x, cfg, f_e_hz)
x = x - mean(x);
n = numel(x);
t = (0:n - 1).' * cfg.Ts;
w = 2 * pi * f_e_hz;
A = [sin(w * t), cos(w * t)];
coef = A \ x;
fit = A * coef;
res = x - fit;
d = sqrt(mean(res .^ 2)) / max(sqrt(mean(fit .^ 2)), 1e-12);
end

function tls = tls_window_estimate(v, cfg, inv_gain)
% Mirrors TlsGainGate::step: skip invalid samples, reset the accumulator only
% after more than INVALID_SAMPLE_LIMIT (8) consecutive skips, and finish a
% window every 256 accepted samples.
amps = cfg.json.sox_amps_per_lsb;
mid = cfg.json.adc_midscale_code;
x = (v(:, 1:3) - mid) * amps;
rail_lo = cfg.json.tls_rail_low_code;
rail_hi = cfg.json.tls_rail_high_code;
N = cfg.json.tls_window_samples;
est = [];
buf = zeros(0, 3);
skip = 0;
prev = [];
have_prev = false;
for i = 1:size(v, 1)
    code = v(i, 1:3);
    flags = bitand(uint16(v(i, 4)), 7);
    if flags ~= 7
        skip = skip + 1;
        if skip > 8, buf = zeros(0, 3); end
        have_prev = false;
        continue;
    end
    if any(code < rail_lo) || any(code > rail_hi)
        buf = zeros(0, 3); skip = 0; have_prev = false;
        continue;
    end
    if have_prev && any(abs(code - prev) > cfg.json.tls_max_step_code)
        buf = zeros(0, 3); skip = 0; have_prev = false;
        continue;
    end
    prev = code; have_prev = true; skip = 0;
    buf(end + 1, :) = x(i, :); %#ok<AGROW>
    if size(buf, 1) >= N
        xx = buf - mean(buf, 1);
        C = (xx.' * xx) / N;
        [V, D] = eig(C);
        [~, j] = min(diag(D));
        nv = V(:, j);
        if sum(nv) < 0, nv = -nv; end
        if all(nv > 1e-6)
            c = 3 * nv / sum(nv);
            if all(abs(c - 1) < 0.08), est(end + 1, :) = c.'; end %#ok<AGROW>
        end
        buf = zeros(0, 3);
    end
end
inv = inv_gain(:).';
tls.expected = 3 * inv / sum(inv);
tls.n_windows = size(est, 1);
if tls.n_windows > 0
    tls.median = median(est, 1);
else
    tls.median = [NaN NaN NaN];
end
end

function ns = measured_deadtime_ns(t, z)
% z columns: [Ha La ia sox adc_pulse].  Collect contiguous runs where both
% devices are off: each PWM edge must show exactly the 500 ns deadtime.
ha = z(:, 1) > 0.5;
la = z(:, 2) > 0.5;
both_off = ~ha & ~la;
runs = [];
k = 1;
while k <= numel(both_off)
    if both_off(k)
        j = k;
        while j < numel(both_off) && both_off(j + 1)
            j = j + 1;
        end
        runs(end + 1) = j - k + 1; %#ok<AGROW>
        k = j + 1;
    else
        k = k + 1;
    end
end
runs = runs(runs <= 10);
d = t(2) - t(1);
if isempty(runs)
    ns = NaN;
else
    ns = median(runs) * d * 1e9;
end
end
