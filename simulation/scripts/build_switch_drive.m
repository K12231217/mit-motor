function build_switch_drive()
%BUILD_SWITCH_DRIVE Build simulation/models/sim_p0_switch_drive.slx from scratch.
%
%   Every block, parameter, and line is created programmatically so the model
%   is fully text-auditable and reproducible in MATLAB R2020b.  No .slx from
%   docs/ref is opened or copied.  Block bodies are read from scripts/*.m.
%
%   Single-rate architecture: the whole model runs on the 250 ns power grid.
%   The 20 kHz current loop is a divider inside its 250 ns block (recompute at
%   n == 0).  This keeps every MATLAB Function input on one discrete rate and
%   avoids EML multirate parsing limits.

cfg = init_params();
mdl = 'sim_p0_switch_drive';
model_path = fullfile(cfg.model_dir, [mdl '.slx']);

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if isfile(model_path)
    delete(model_path);
end

new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step');
set_param(mdl, 'Solver', 'FixedStepDiscrete');
set_param(mdl, 'FixedStep', 'par_t_power');
set_param(mdl, 'StopTime', 'par_stop_time');
set_param(mdl, 'StartTime', '0');
set_param(mdl, 'ReturnWorkspaceOutputs', 'on');
set_param(mdl, 'SaveTime', 'on');
set_param(mdl, 'SaveOutput', 'off');
set_param(mdl, 'SignalLogging', 'off');

% ---- power stage ----------------------------------------------------------
add_block('powerlib/powergui', [mdl '/powergui'], 'Position', [30 30 70 70]);
set_param([mdl '/powergui'], 'SimulationMode', 'Discrete');
set_param([mdl '/powergui'], 'SampleTime', 'par_t_power');
set_param([mdl '/powergui'], 'SolverType', 'Tustin/Backward Euler (TBE)');
set_param([mdl '/powergui'], 'x0status', 'blocks');

add_block('powerlib/Electrical Sources/DC Voltage Source', [mdl '/Vdc'], ...
    'Position', [40 180 80 260]);
set_param([mdl '/Vdc'], 'Amplitude', 'par_vbus');
set_param([mdl '/Vdc'], 'Measurements', 'None');

add_block('powerlib/Elements/Ground', [mdl '/Gnd'], 'Position', [40 330 70 360]);

add_block('powerlib/Power Electronics/Universal Bridge', [mdl '/Bridge'], ...
    'Position', [170 140 250 320]);
set_param([mdl '/Bridge'], 'Arms', '3');
set_param([mdl '/Bridge'], 'Device', 'MOSFET / Diodes');
set_param([mdl '/Bridge'], 'Ron', '0.06');
set_param([mdl '/Bridge'], 'Lon', '0');
set_param([mdl '/Bridge'], 'ForwardVoltages', '[0 0]');
% Rs = 1e9 with Cs = inf leaves only a nA-level resistive path: no artificial
% leakage, but the solver still sees a defined snubber branch.
set_param([mdl '/Bridge'], 'SnubberResistance', '1e9');
set_param([mdl '/Bridge'], 'SnubberCapacitance', 'inf');
set_param([mdl '/Bridge'], 'Measurements', 'None');

add_block('powerlib/Measurements/Current Measurement', [mdl '/Ia'], ...
    'Position', [320 130 360 170]);
add_block('powerlib/Measurements/Current Measurement', [mdl '/Ib'], ...
    'Position', [320 190 360 230]);
add_block('powerlib/Measurements/Current Measurement', [mdl '/Ic'], ...
    'Position', [320 250 360 290]);
set_param([mdl '/Ia'], 'OutputType', 'Real-Imag');
set_param([mdl '/Ib'], 'OutputType', 'Real-Imag');
set_param([mdl '/Ic'], 'OutputType', 'Real-Imag');

add_block('powerlib/Machines/Permanent Magnet Synchronous Machine', ...
    [mdl '/PMSM'], 'Position', [430 100 540 320]);
set_param([mdl '/PMSM'], 'NbPhases', '3');
set_param([mdl '/PMSM'], 'FluxDistribution', 'Sinusoidal');
set_param([mdl '/PMSM'], 'RotorType', 'Round');
set_param([mdl '/PMSM'], 'MechanicalLoad', 'Speed w');
set_param([mdl '/PMSM'], 'PresetModel', 'No');
set_param([mdl '/PMSM'], 'ShowDetailedParameters', 'on');
set_param([mdl '/PMSM'], 'MeasurementBus', 'off');
set_param([mdl '/PMSM'], 'Resistance', 'par_r_ohm');
set_param([mdl '/PMSM'], 'Inductance', 'par_l_h');
set_param([mdl '/PMSM'], 'dqInductances', '[par_ld_h par_lq_h]');
set_param([mdl '/PMSM'], 'La', 'par_l_h');
set_param([mdl '/PMSM'], 'MachineConstant', ...
    'Flux linkage established by magnets (V.s)');
set_param([mdl '/PMSM'], 'Flux', 'par_flux');
set_param([mdl '/PMSM'], 'PolePairs', 'par_pole_pairs');
set_param([mdl '/PMSM'], 'Mechanical', '[par_J 0 par_pole_pairs 0]');
set_param([mdl '/PMSM'], 'InitialConditions', '[0 0 0 0]');
set_param([mdl '/PMSM'], 'RefAngle', ...
    'Aligned with phase A axis (original Park)');
set_param([mdl '/PMSM'], 'IterativeDiscreteModel', ...
    'Trapezoidal non iterative');

add_block('simulink/Sources/Constant', [mdl '/wm_cmd'], ...
    'Position', [320 380 380 410]);
set_param([mdl '/wm_cmd'], 'Value', 'wm_mech_rad_s');

% ---- fast 250 ns anchor ---------------------------------------------------
add_block('simulink/Sources/Counter Limited', [mdl '/Counter'], ...
    'Position', [80 470 130 510]);
set_param([mdl '/Counter'], 'uplimit', 'par_n_pwm - 1');
set_param([mdl '/Counter'], 'tsamp', 'par_t_power');

% ---- 20 kHz controller (divider inside the 250 ns block) ------------------
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/FocCtrl'], ...
    'Position', [640 560 770 700]);
set_function_script([mdl '/FocCtrl'], ...
    fullfile(cfg.scripts_dir, 'foc_ctrl_block.m'), ...
    fullfile(cfg.scripts_dir, 'foc_ctrl_step.m'));

add_block('simulink/Sources/Constant', [mdl '/wm_e'], ...
    'Position', [560 600 610 630]);
set_param([mdl '/wm_e'], 'Value', 'wm_electrical_rad_s');
add_block('simulink/Sources/Constant', [mdl '/Vbus'], ...
    'Position', [560 650 610 680]);
set_param([mdl '/Vbus'], 'Value', 'par_vbus');

% Parameter vectors are constant signals: R2020b MATLAB Function codegen
% cannot size direct workspace references reliably.
names = {'Pctrl', 'Psense', 'Ptel'};
vals = {'par_ctrl', 'par_sense', 'par_tel'};
for k = 1:3
    add_block('simulink/Sources/Constant', [mdl '/' names{k}], ...
        'Position', [480 760 + 40 * k, 560 790 + 40 * k]);
    set_param([mdl '/' names{k}], 'Value', vals{k});
end
add_block('simulink/Sources/Constant', [mdl '/PnPwm'], ...
    'Position', [480 850 560 880]);
set_param([mdl '/PnPwm'], 'Value', 'par_n_pwm');

% ---- 250 ns gates / sense / ADC ------------------------------------------
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/PwmGates'], ...
    'Position', [880 130 1020 290]);
set_function_script([mdl '/PwmGates'], ...
    fullfile(cfg.scripts_dir, 'pwm_gates_block.m'));
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Sense'], ...
    'Position', [880 390 1020 550]);
set_function_script([mdl '/Sense'], fullfile(cfg.scripts_dir, 'sense_block.m'));

% 250 ns unit delays on the measured currents break the algebraic loop
% gates -> SPS bridge -> current measurement -> sense block.  The delay is one
% power step, negligible against the 260 ns RC frontend it feeds.
for k = 1:3
    name = sprintf('CurDelay%d', k);
    add_block('simulink/Discrete/Unit Delay', [mdl '/' name], ...
        'Position', [400 620 + 40 * k, 430 650 + 40 * k]);
    set_param([mdl '/' name], 'SampleTime', 'par_t_power');
    set_param([mdl '/' name], 'InitialCondition', '0');
end

% Explicitly typed duty signals: without a declared type/rate the EML parser
% cannot resolve PwmGates inside the gate -> plant -> sense -> control loop.
for k = 1:3
    name = sprintf('Dsig%d', k);
    add_block('simulink/Signal Attributes/Signal Specification', [mdl '/' name], ...
        'Position', [780 500 + 40 * k, 810 530 + 40 * k]);
    set_param([mdl '/' name], 'OutDataTypeStr', 'double');
    set_param([mdl '/' name], 'SampleTime', 'par_t_power');
    set_param([mdl '/' name], 'Dimensions', '1');
end

% One power step of delay on the gate vector entering the sense block breaks
% the remaining algebraic loop gate -> sense -> control -> gate.
add_block('simulink/Discrete/Unit Delay', [mdl '/GateDelay'], ...
    'Position', [880 330 910 360]);
set_param([mdl '/GateDelay'], 'SampleTime', 'par_t_power');
set_param([mdl '/GateDelay'], 'InitialCondition', 'zeros(1,6)');

% ---- per-period trace + metrics -----------------------------------------
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Telemetry'], ...
    'Position', [1060 400 1190 620]);
set_function_script([mdl '/Telemetry'], ...
    fullfile(cfg.scripts_dir, 'telemetry_block.m'));

add_block('simulink/Sinks/Terminator', [mdl '/PmsmTerm'], ...
    'Position', [570 100 600 120]);
for k = 4:7
    add_block('simulink/Sinks/Terminator', [mdl sprintf('/FocTerm%d', k)], ...
        'Position', [800 720 + 25 * k, 830 740 + 25 * k]);
end

add_block('simulink/Sinks/To Workspace', [mdl '/trace_log'], ...
    'Position', [1250 460 1320 520]);
set_param([mdl '/trace_log'], 'VariableName', 'trace_log');
set_param([mdl '/trace_log'], 'SaveFormat', 'Structure With Time');
set_param([mdl '/trace_log'], 'SampleTime', 'par_ts');

% ---- fast zoom log -------------------------------------------------------
add_block('simulink/Signal Routing/Mux', [mdl '/ZoomMux'], ...
    'Position', [1080 700 1110 820]);
set_param([mdl '/ZoomMux'], 'Inputs', '5');
add_block('simulink/Sinks/To Workspace', [mdl '/zoom_log'], ...
    'Position', [1150 740 1220 800]);
set_param([mdl '/zoom_log'], 'VariableName', 'zoom_log');
set_param([mdl '/zoom_log'], 'SaveFormat', 'Structure With Time');
set_param([mdl '/zoom_log'], 'SampleTime', '-1');

% ---- electrical connections ---------------------------------------------
add_line(mdl, 'Vdc/RConn1', 'Bridge/RConn1', 'autorouting', 'on');
add_line(mdl, 'Vdc/LConn1', 'Bridge/RConn2', 'autorouting', 'on');
add_line(mdl, 'Vdc/LConn1', 'Gnd/LConn1', 'autorouting', 'on');
add_line(mdl, 'Bridge/LConn1', 'Ia/LConn1', 'autorouting', 'on');
add_line(mdl, 'Ia/RConn1', 'PMSM/LConn1', 'autorouting', 'on');
add_line(mdl, 'Bridge/LConn2', 'Ib/LConn1', 'autorouting', 'on');
add_line(mdl, 'Ib/RConn1', 'PMSM/LConn2', 'autorouting', 'on');
add_line(mdl, 'Bridge/LConn3', 'Ic/LConn1', 'autorouting', 'on');
add_line(mdl, 'Ic/RConn1', 'PMSM/LConn3', 'autorouting', 'on');
add_line(mdl, 'wm_cmd/1', 'PMSM/1', 'autorouting', 'on');
add_line(mdl, 'PMSM/1', 'PmsmTerm/1', 'autorouting', 'on');
for k = 4:7
    add_line(mdl, sprintf('FocCtrl/%d', k), sprintf('FocTerm%d/1', k), 'autorouting', 'on');
end

% ---- signal connections --------------------------------------------------
add_line(mdl, 'Counter/1', 'FocCtrl/1', 'autorouting', 'on');
add_line(mdl, 'Counter/1', 'PwmGates/1', 'autorouting', 'on');
add_line(mdl, 'Counter/1', 'Sense/1', 'autorouting', 'on');
add_line(mdl, 'Counter/1', 'Telemetry/1', 'autorouting', 'on');

add_line(mdl, 'PwmGates/1', 'Bridge/1', 'autorouting', 'on');
add_line(mdl, 'PwmGates/1', 'GateDelay/1', 'autorouting', 'on');
add_line(mdl, 'GateDelay/1', 'Sense/5', 'autorouting', 'on');
add_line(mdl, 'PnPwm/1', 'PwmGates/5', 'autorouting', 'on');

% Current measurement -> 250 ns unit delay -> sense + telemetry.
cur_names = {'Ia', 'Ib', 'Ic'};
for k = 1:3
    add_line(mdl, sprintf('%s/1', cur_names{k}), sprintf('CurDelay%d/1', k), ...
        'autorouting', 'on');
    add_line(mdl, sprintf('CurDelay%d/1', k), sprintf('Sense/%d', k + 1), ...
        'autorouting', 'on');
    add_line(mdl, sprintf('CurDelay%d/1', k), sprintf('Telemetry/%d', k + 7), ...
        'autorouting', 'on');
end

% Held ADC codes feed the controller and the trace row.
for k = 1:3
    add_line(mdl, sprintf('Sense/%d', k), sprintf('FocCtrl/%d', k + 1), ...
        'autorouting', 'on');
    add_line(mdl, sprintf('Sense/%d', k), sprintf('Telemetry/%d', k + 1), ...
        'autorouting', 'on');
end

% Controller duties -> gates and telemetry, all on the 250 ns grid.
for k = 1:3
    add_line(mdl, sprintf('FocCtrl/%d', k), sprintf('Dsig%d/1', k), ...
        'autorouting', 'on');
    add_line(mdl, sprintf('Dsig%d/1', k), sprintf('PwmGates/%d', k + 1), ...
        'autorouting', 'on');
    add_line(mdl, sprintf('FocCtrl/%d', k), sprintf('Telemetry/%d', k + 4), ...
        'autorouting', 'on');
end

add_line(mdl, 'wm_e/1', 'FocCtrl/5', 'autorouting', 'on');
add_line(mdl, 'wm_e/1', 'Telemetry/11', 'autorouting', 'on');
add_line(mdl, 'Vbus/1', 'FocCtrl/6', 'autorouting', 'on');
add_line(mdl, 'Pctrl/1', 'FocCtrl/7', 'autorouting', 'on');
add_line(mdl, 'Psense/1', 'Sense/6', 'autorouting', 'on');
add_line(mdl, 'Ptel/1', 'Telemetry/12', 'autorouting', 'on');

% Trace row and fast zoom log.
add_line(mdl, 'Telemetry/1', 'trace_log/1', 'autorouting', 'on');
add_line(mdl, 'PwmGates/2', 'ZoomMux/1', 'autorouting', 'on');  % Ha
add_line(mdl, 'PwmGates/3', 'ZoomMux/2', 'autorouting', 'on');  % La
add_line(mdl, 'Ia/1', 'ZoomMux/3', 'autorouting', 'on');        % true i_a
add_line(mdl, 'Sense/4', 'ZoomMux/4', 'autorouting', 'on');     % i_sox_a
add_line(mdl, 'Sense/5', 'ZoomMux/5', 'autorouting', 'on');     % adc pulse
add_line(mdl, 'ZoomMux/1', 'zoom_log/1', 'autorouting', 'on');

save_system(mdl, model_path);
fprintf('built %s\n', model_path);
fprintf('blocks=%d lines=%d\n', numel(find_system(mdl, 'Type', 'Block')), ...
    numel(find_system(mdl, 'FindAll', 'on', 'Type', 'Line')));
end

function set_function_script(blk, path, extra_path)
% The block body must not reuse the name of an external .m file on the path:
% the R2020b MATLAB Function parser then resolves the signature recursively.
% Rename the entry function to a unique lower-case name.
[~, bname] = fileparts(blk);
code = fileread(path);
if nargin > 2
    code = [code newline fileread(extra_path)];
end
nl = find(code == 10, 1);
head = code(1:nl - 1);
rest = code(nl:end);
head = regexprep(head, '=\s*[A-Za-z]\w*\s*\(', ...
    ['= blk_' lower(bname) '('], 'once');
code = [head rest];
cfg = get_param(blk, 'MATLABFunctionConfiguration');
cfg.FunctionScript = code;
cfg.SampleTime = '-1';
end
