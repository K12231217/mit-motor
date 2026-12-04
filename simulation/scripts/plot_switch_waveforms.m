%PLOT_SWITCH_WAVEFORMS Render the microsecond switching zoom to PNG files.
%
%   Reads simulation/out/zoom_case3.mat produced by run_switch_cases.m and
%   writes gate, current and ADC-sampling plots into simulation/out/.

sim_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(sim_root, 'scripts'));
cfg = init_params();
mat_path = fullfile(cfg.out_dir, 'zoom_case3.mat');
assert(isfile(mat_path), 'run run_switch_cases.m first (missing %s)', mat_path);
load(mat_path, 't3', 'z3');
if ~isfolder(cfg.out_dir), mkdir(cfg.out_dir); end

t_us = (t3 - t3(1)) * 1e6;
ha = z3(:, 1);
la = z3(:, 2);
ia = z3(:, 3);
sox = z3(:, 4);
pulse = z3(:, 5);

% ---- 1. gates + deadtime --------------------------------------------------
f1 = figure('Visible', 'off', 'Position', [100 100 900 420]);
stairs(t_us, ha + 1.2, 'LineWidth', 1.2, 'Color', [0 0.45 0.74]);
hold on;
stairs(t_us, la, 'LineWidth', 1.2, 'Color', [0.85 0.33 0.1]);
ylim([-0.2 2.4]);
yticks([0 1 1.2 2.2]);
yticklabels({'L_a', 'H_a', '', ''});
xlabel('time (us)');
title('Phase A gates: 500 ns deadtime at both edges (250 ns power grid)');
grid on;
legend({'H_a (offset +1.2)', 'L_a'}, 'Location', 'southoutside', 'Orientation', 'horizontal');
print(f1, '-dpng', '-r150', fullfile(cfg.out_dir, 'switch_zoom_gates.png'));
close(f1);

% ---- 2. true current, RC-filtered sense, ADC instants --------------------
f2 = figure('Visible', 'off', 'Position', [100 100 900 560]);
ax1 = subplot(2, 1, 1);
plot(t_us, ia, 'LineWidth', 1.2, 'Color', [0 0.45 0.74]);
xlabel('time (us)');
ylabel('i_a (A)');
title('True phase current i_a over 10 PWM cycles');
grid on;

ax2 = subplot(2, 1, 2);
plot(t_us, sox, 'LineWidth', 1.2, 'Color', [0.85 0.33 0.1]);
hold on;
stem(t_us(pulse > 0.5), sox(pulse > 0.5), 'filled', ...
    'Color', [0 0.6 0.2], 'MarkerSize', 4);
xlim([0, 100]);
xlabel('time (us)');
ylabel('i_{SOx,a} (A)');
title('Low-side RC sense (260 ns) and the held ADC latch each period');
legend({'i_{SOx,a}(t)', 'ADC sample'}, 'Location', 'best');
grid on;
print(f2, '-dpng', '-r150', fullfile(cfg.out_dir, 'switch_zoom_current.png'));
close(f2);

% ---- 3. deadtime close-up -------------------------------------------------
% First rising edge of H_a: annotate the two-sample both-off interval.
i_edge = find(diff([0; ha]) == 1, 1, 'first');
if isempty(i_edge), i_edge = 10; end
lo = max(1, i_edge - 4);
hi = min(numel(t_us), i_edge + 8);
f3 = figure('Visible', 'off', 'Position', [100 100 800 380]);
stairs(t_us(lo:hi), ha(lo:hi) + 1.2, 'LineWidth', 1.5, 'Color', [0 0.45 0.74]);
hold on;
stairs(t_us(lo:hi), la(lo:hi), 'LineWidth', 1.5, 'Color', [0.85 0.33 0.1]);
ylim([-0.2 2.4]);
yticks([0 1 1.2 2.2]);
yticklabels({'L_a', 'H_a', '', ''});
xlabel('time (us)');
title(sprintf('Deadtime close-up: both devices OFF for %.0f ns', ...
    cfg.json.pwm_deadtime_ns));
grid on;
print(f3, '-dpng', '-r150', fullfile(cfg.out_dir, 'switch_zoom_deadtime.png'));
close(f3);

fprintf('wrote %s\n', fullfile(cfg.out_dir, 'switch_zoom_gates.png'));
fprintf('wrote %s\n', fullfile(cfg.out_dir, 'switch_zoom_current.png'));
fprintf('wrote %s\n', fullfile(cfg.out_dir, 'switch_zoom_deadtime.png'));
