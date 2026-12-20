function build_current_loop_model(out_dir)
%BUILD_CURRENT_LOOP_MODEL Programmatically constructs, arranges, saves, and
% exports the visual Simulink model wk4310h_current_loop.slx.

    if nargin < 1 || isempty(out_dir)
        out_dir = fileparts(mfilename('fullpath'));
    end
    model = 'wk4310h_current_loop';
    slx_path = fullfile(out_dir, [model '.slx']);

    % Initialize default base workspace parameters so model compiles cleanly
    P = params_wk4310h();
    init_default_workspace(P);

    if bdIsLoaded(model)
        close_system(model, 0);
    end
    if exist(slx_path, 'file')
        delete(slx_path);
    end

    new_system(model);
    open_system(model);

    % Fixed-step RK4 solver: h = 2.5 us (20 substeps per Ts=50 us, 10 per Ts/2)
    set_param(model, ...
        'SolverType', 'Fixed-step', ...
        'Solver', 'ode4', ...
        'FixedStep', 'Ts/20', ...
        'StartTime', '0.0', ...
        'StopTime', 't_stop', ...
        'SaveTime', 'on', ...
        'TimeSaveName', 'tout', ...
        'ReturnWorkspaceOutputs', 'on', ...
        'SingleTaskRateTransMsg', 'none', ...
        'EnableMultiTasking', 'off');

    % =====================================================================
    % 1. TOP-LEVEL BLOCKS
    % =====================================================================
    build_ref_generator([model '/Ref_Generator']);
    add_block('simulink/Sources/Constant', [model '/Omega_e'], ...
        'Value', 'omega_e_val', 'SampleTime', 'Ts', 'Position', [40 240 120 270]);
    build_controller_subsystem([model '/Current_Controller_20kHz']);
    build_pwm_inverter_subsystem([model '/PWM_Delay_Inverter']);
    build_pmsm_plant_subsystem([model '/PMSM_dq_Plant']);
    build_adc_subsystem([model '/ADC_Noise_Quant']);

    % Scopes & Logging (visible Scope + To Workspace)
    add_block('simulink/Signal Routing/Mux', [model '/Mux_Iq'], ...
        'Inputs', '3', 'Position', [960 40 965 110]);
    add_block('simulink/Signal Routing/Mux', [model '/Mux_Id'], ...
        'Inputs', '2', 'Position', [960 140 965 190]);
    add_block('simulink/Signal Routing/Mux', [model '/Mux_Vdq'], ...
        'Inputs', '2', 'Position', [960 220 965 270]);

    add_block('simulink/Sinks/Scope', [model '/Scope_Current_Voltage'], ...
        'NumInputPorts', '3', 'Position', [1040 100 1090 190]);
    cfg = get_param([model '/Scope_Current_Voltage'], 'ScopeConfiguration');
    cfg.LayoutDimensions = [3 1];
    cfg.OpenAtSimulationStart = false;

    add_block('simulink/Signal Routing/Mux', [model '/Mux_Log'], ...
        'Inputs', '8', 'Position', [960 320 965 440]);
    add_block('simulink/Sinks/To Workspace', [model '/Log_Signals'], ...
        'VariableName', 'sim_log', 'SaveFormat', 'Array', ...
        'SampleTime', 'Ts/20', 'Position', [1030 365 1110 395]);

    % Top-level wiring
    % Ref_Generator -> Controller
    add_line(model, 'Ref_Generator/1', 'Current_Controller_20kHz/1', 'autorouting', 'on');
    add_line(model, 'Ref_Generator/2', 'Current_Controller_20kHz/2', 'autorouting', 'on');
    % ADC feedback -> Controller
    add_line(model, 'ADC_Noise_Quant/1', 'Current_Controller_20kHz/3', 'autorouting', 'on');
    add_line(model, 'ADC_Noise_Quant/2', 'Current_Controller_20kHz/4', 'autorouting', 'on');
    % Omega_e -> Controller & Plant
    add_line(model, 'Omega_e/1', 'Current_Controller_20kHz/5', 'autorouting', 'on');
    add_line(model, 'Omega_e/1', 'PMSM_dq_Plant/3', 'autorouting', 'on');
    % Controller -> PWM_Delay_Inverter
    add_line(model, 'Current_Controller_20kHz/1', 'PWM_Delay_Inverter/1', 'autorouting', 'on');
    add_line(model, 'Current_Controller_20kHz/2', 'PWM_Delay_Inverter/2', 'autorouting', 'on');
    % PWM_Delay_Inverter -> PMSM_dq_Plant
    add_line(model, 'PWM_Delay_Inverter/1', 'PMSM_dq_Plant/1', 'autorouting', 'on');
    add_line(model, 'PWM_Delay_Inverter/2', 'PMSM_dq_Plant/2', 'autorouting', 'on');
    % Plant -> ADC & PWM_Delay_Inverter (for deadtime current sign)
    add_line(model, 'PMSM_dq_Plant/1', 'ADC_Noise_Quant/1', 'autorouting', 'on');
    add_line(model, 'PMSM_dq_Plant/2', 'ADC_Noise_Quant/2', 'autorouting', 'on');
    add_line(model, 'PMSM_dq_Plant/1', 'PWM_Delay_Inverter/3', 'autorouting', 'on');
    add_line(model, 'PMSM_dq_Plant/2', 'PWM_Delay_Inverter/4', 'autorouting', 'on');

    % Scope wiring
    add_line(model, 'Ref_Generator/2', 'Mux_Iq/1', 'autorouting', 'on');
    add_line(model, 'PMSM_dq_Plant/2', 'Mux_Iq/2', 'autorouting', 'on');
    add_line(model, 'ADC_Noise_Quant/2', 'Mux_Iq/3', 'autorouting', 'on');
    add_line(model, 'Mux_Iq/1', 'Scope_Current_Voltage/1', 'autorouting', 'on');

    add_line(model, 'Ref_Generator/1', 'Mux_Id/1', 'autorouting', 'on');
    add_line(model, 'PMSM_dq_Plant/1', 'Mux_Id/2', 'autorouting', 'on');
    add_line(model, 'Mux_Id/1', 'Scope_Current_Voltage/2', 'autorouting', 'on');

    add_line(model, 'Current_Controller_20kHz/1', 'Mux_Vdq/1', 'autorouting', 'on');
    add_line(model, 'Current_Controller_20kHz/2', 'Mux_Vdq/2', 'autorouting', 'on');
    add_line(model, 'Mux_Vdq/1', 'Scope_Current_Voltage/3', 'autorouting', 'on');

    % Log_Signals: [id_ref, iq_ref, id_true, iq_true, id_meas, iq_meas, vd_cmd, vq_cmd]
    add_line(model, 'Ref_Generator/1', 'Mux_Log/1', 'autorouting', 'on');
    add_line(model, 'Ref_Generator/2', 'Mux_Log/2', 'autorouting', 'on');
    add_line(model, 'PMSM_dq_Plant/1', 'Mux_Log/3', 'autorouting', 'on');
    add_line(model, 'PMSM_dq_Plant/2', 'Mux_Log/4', 'autorouting', 'on');
    add_line(model, 'ADC_Noise_Quant/1', 'Mux_Log/5', 'autorouting', 'on');
    add_line(model, 'ADC_Noise_Quant/2', 'Mux_Log/6', 'autorouting', 'on');
    add_line(model, 'Current_Controller_20kHz/1', 'Mux_Log/7', 'autorouting', 'on');
    add_line(model, 'Current_Controller_20kHz/2', 'Mux_Log/8', 'autorouting', 'on');
    add_line(model, 'Mux_Log/1', 'Log_Signals/1', 'autorouting', 'on');

    % Color-code top-level subsystems and disable busy content previews
    top_subs = { ...
        'Ref_Generator',            'lightBlue'; ...
        'Current_Controller_20kHz', 'cyan'; ...
        'PWM_Delay_Inverter',       'orange'; ...
        'PMSM_dq_Plant',            'green'; ...
        'ADC_Noise_Quant',          'yellow' ...
    };
    for k = 1:size(top_subs, 1)
        blk = [model '/' top_subs{k,1}];
        set_param(blk, 'BackgroundColor', top_subs{k,2});
        try
            set_param(blk, 'ContentPreviewEnabled', 'off');
        catch
        end
    end
    try
        set_param([model '/Current_Controller_20kHz/Decoupling_BEMF'], 'ContentPreviewEnabled', 'off');
        set_param([model '/Current_Controller_20kHz/Voltage_Circle_Clamp'], 'ContentPreviewEnabled', 'off');
    catch
    end

    % Arrange all subsystems automatically, and set clean left-to-right flow on top level
    subsys_list = { ...
        [model '/Ref_Generator'], ...
        [model '/Current_Controller_20kHz'], ...
        [model '/Current_Controller_20kHz/Decoupling_BEMF'], ...
        [model '/Current_Controller_20kHz/Voltage_Circle_Clamp'], ...
        [model '/PWM_Delay_Inverter'], ...
        [model '/PMSM_dq_Plant'], ...
        [model '/ADC_Noise_Quant'] ...
    };
    for k = 1:numel(subsys_list)
        try
            Simulink.BlockDiagram.arrangeSystem(subsys_list{k}, 'FullLayout', 'true');
        catch
            Simulink.BlockDiagram.arrangeSystem(subsys_list{k});
        end
    end

    % Arrange top level cleanly in classic control-loop flow (L->R forward, R->L feedback)
    set_param([model '/Ref_Generator'],            'Position', [40  60  170 150]);
    set_param([model '/Omega_e'],                  'Position', [60  200 150 230]);
    set_param([model '/Current_Controller_20kHz'], 'Position', [250 55  440 215]);
    set_param([model '/PWM_Delay_Inverter'],       'Position', [520 55  700 205]);
    set_param([model '/PMSM_dq_Plant'],            'Position', [780 55  940 205]);
    set_param([model '/ADC_Noise_Quant'],          'Position', [520 295 700 375], 'Orientation', 'left');
    set_param([model '/Mux_Iq'],                   'Position', [1030 35  1035 105]);
    set_param([model '/Mux_Id'],                   'Position', [1030 130 1035 180]);
    set_param([model '/Mux_Vdq'],                  'Position', [1030 205 1035 255]);
    set_param([model '/Scope_Current_Voltage'],    'Position', [1110 95  1165 185]);
    set_param([model '/Mux_Log'],                  'Position', [1030 295 1035 415]);
    set_param([model '/Log_Signals'],              'Position', [1100 340 1185 370]);
    Simulink.BlockDiagram.arrangeSystem(model, 'FullLayout', 'false');

    % Save model & keep open visibly
    save_system(model, slx_path);
    open_system(model);
    set_param(model, 'ZoomFactor', 'FitSystem');

    % Export high-res PNGs of top-level and controller subsystem
    top_png = fullfile(out_dir, 'simulink_model_top.png');
    ctrl_png = fullfile(out_dir, 'simulink_controller_subsys.png');
    print(['-s' model], '-dpng', '-r220', top_png);

    open_system([model '/Current_Controller_20kHz']);
    set_param([model '/Current_Controller_20kHz'], 'ZoomFactor', 'FitSystem');
    print(['-s' model '/Current_Controller_20kHz'], '-dpng', '-r220', ctrl_png);

    % Bring top-level diagram back in front
    open_system(model);

    fprintf('[build_current_loop_model] Saved %s\n', slx_path);
    fprintf('[build_current_loop_model] Exported %s and %s\n', top_png, ctrl_png);
end

function init_default_workspace(P)
    assignin('base', 'Ts', P.Ts);
    assignin('base', 't_stop', 0.008);
    assignin('base', 'id_step_val', 0.0);
    assignin('base', 'id_step_time', 0.0005);
    assignin('base', 'iq_step1_val', P.I_nom);
    assignin('base', 'iq_step1_time', 0.0005);
    assignin('base', 'iq_step2_delta', 0.0);
    assignin('base', 'iq_step2_time', 0.005);
    assignin('base', 'omega_e_val', 0.0);

    % Nominal controller params (baseline S0)
    assignin('base', 'kp_d', P.L * P.bw_baseline_rad_s);
    assignin('base', 'ki_d', P.R * P.bw_baseline_rad_s);
    assignin('base', 'kp_q', P.L * P.bw_baseline_rad_s);
    assignin('base', 'ki_q', P.R * P.bw_baseline_rad_s);
    assignin('base', 'Ld_nom', P.Ld);
    assignin('base', 'Lq_nom', P.Lq);
    assignin('base', 'flux_nom', P.flux);
    assignin('base', 'V_max', P.V_max);
    assignin('base', 'dec_en', 1.0);
    assignin('base', 'bemf_en', 1.0);
    assignin('base', 'aw_en', 1.0);
    assignin('base', 'cvcr_en', 0.0);

    % PWM / Inverter
    assignin('base', 'pwm_delay_half_ticks', 2); % 2 -> 1.0Ts OCPE + 0.5Ts ZOH = 1.5Ts
    assignin('base', 'dt_en', 0.0);
    assignin('base', 'V_dt_dq', P.V_dt_dq);
    assignin('base', 'i_dt_smooth', P.i_dt_smooth);

    % Actual Plant params (support R/L perturbation)
    assignin('base', 'R_act', P.R);
    assignin('base', 'Ld_act', P.Ld);
    assignin('base', 'Lq_act', P.Lq);
    assignin('base', 'flux_act', P.flux);

    % ADC & Feedback LPF
    assignin('base', 'noise_en', 0.0);
    assignin('base', 'quant_en', 0.0);
    assignin('base', 'lpf_en', 0.0);
    assignin('base', 'adc_sigma_A', P.adc_sigma_A);
    assignin('base', 'sox_lsb', P.SOX_A_per_LSB);
    assignin('base', 'alpha_lpf', P.alpha_lpf_yh);
end

function build_ref_generator(sub)
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', [40 80 150 180]);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Sources/Step', [sub '/Id_Step'], ...
        'Time', 'id_step_time', 'Before', '0', 'After', 'id_step_val', 'SampleTime', 'Ts');
    add_block('simulink/Sources/Step', [sub '/Iq_Step1'], ...
        'Time', 'iq_step1_time', 'Before', '0', 'After', 'iq_step1_val', 'SampleTime', 'Ts');
    add_block('simulink/Sources/Step', [sub '/Iq_Step2'], ...
        'Time', 'iq_step2_time', 'Before', '0', 'After', 'iq_step2_delta', 'SampleTime', 'Ts');
    add_block('simulink/Math Operations/Sum', [sub '/Sum_IqRef'], 'Inputs', '++');

    add_block('simulink/Ports & Subsystems/Out1', [sub '/id_ref']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/iq_ref']);

    add_line(sub, 'Id_Step/1', 'id_ref/1');
    add_line(sub, 'Iq_Step1/1', 'Sum_IqRef/1');
    add_line(sub, 'Iq_Step2/1', 'Sum_IqRef/2');
    add_line(sub, 'Sum_IqRef/1', 'iq_ref/1');
end

function build_controller_subsystem(sub)
% Faithfully implements chain_pid.rs + chain_current.rs:
%   Backward Euler PI: I_cand[k] = I[k-1] + Ki*Ts*e[k] (+ optional CVCR cross term)
%   u_raw[k] = Kp*e[k] + I_cand[k]
%   Decoupling + BEMF FF: vd_u = u_d_raw - dec_vd; vq_u = u_q_raw + dec_vq + dec_bemf
%   d-priority voltage circle clamp (V_max)
%   Back-calc anti-windup: I_d[k] = (vd + dec_vd) - p_d; I_q[k] = (vq - dec_vq - dec_bemf) - p_q
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', [240 70 430 230]);
    Simulink.SubSystem.deleteContents(sub);

    % Ports
    add_block('simulink/Ports & Subsystems/In1', [sub '/id_ref']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/iq_ref']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/id_meas']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/iq_meas']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/omega_e']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/vd_cmd']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/vq_cmd']);

    % Tracking errors
    add_block('simulink/Math Operations/Sum', [sub '/Sum_ed'], 'Inputs', '+-');
    add_block('simulink/Math Operations/Sum', [sub '/Sum_eq'], 'Inputs', '+-');
    add_line(sub, 'id_ref/1',  'Sum_ed/1');
    add_line(sub, 'id_meas/1', 'Sum_ed/2');
    add_line(sub, 'iq_ref/1',  'Sum_eq/1');
    add_line(sub, 'iq_meas/1', 'Sum_eq/2');

    % Proportional paths
    add_block('simulink/Math Operations/Gain', [sub '/Kp_d'], 'Gain', 'kp_d');
    add_block('simulink/Math Operations/Gain', [sub '/Kp_q'], 'Gain', 'kp_q');
    add_line(sub, 'Sum_ed/1', 'Kp_d/1');
    add_line(sub, 'Sum_eq/1', 'Kp_q/1');

    % Integral step (Backward Euler): Ki*Ts*e[k]
    add_block('simulink/Math Operations/Gain', [sub '/KiTs_d'], 'Gain', 'ki_d * Ts');
    add_block('simulink/Math Operations/Gain', [sub '/KiTs_q'], 'Gain', 'ki_q * Ts');
    add_line(sub, 'Sum_ed/1', 'KiTs_d/1');
    add_line(sub, 'Sum_eq/1', 'KiTs_q/1');

    % Optional CVCR cross-integral coupling:
    %   d-axis: -cvcr_en * omega_e * kp_d * Ts * eq
    %   q-axis: +cvcr_en * omega_e * kp_q * Ts * ed
    add_block('simulink/Math Operations/Product', [sub '/Prod_CVCR_d'], 'Inputs', '**');
    add_block('simulink/Math Operations/Gain', [sub '/Gain_CVCR_d'], 'Gain', 'cvcr_en * kp_d * Ts');
    add_line(sub, 'omega_e/1', 'Prod_CVCR_d/1');
    add_line(sub, 'Sum_eq/1',  'Prod_CVCR_d/2');
    add_line(sub, 'Prod_CVCR_d/1', 'Gain_CVCR_d/1');

    add_block('simulink/Math Operations/Product', [sub '/Prod_CVCR_q'], 'Inputs', '**');
    add_block('simulink/Math Operations/Gain', [sub '/Gain_CVCR_q'], 'Gain', 'cvcr_en * kp_q * Ts');
    add_line(sub, 'omega_e/1', 'Prod_CVCR_q/1');
    add_line(sub, 'Sum_ed/1',  'Prod_CVCR_q/2');
    add_line(sub, 'Prod_CVCR_q/1', 'Gain_CVCR_q/1');

    % Integrator states I[k-1] -> I_cand[k]
    add_block('simulink/Discrete/Unit Delay', [sub '/IntState_d'], 'SampleTime', 'Ts', 'InitialCondition', '0');
    add_block('simulink/Discrete/Unit Delay', [sub '/IntState_q'], 'SampleTime', 'Ts', 'InitialCondition', '0');
    add_block('simulink/Math Operations/Sum', [sub '/Sum_Int_d'], 'Inputs', '++-');
    add_block('simulink/Math Operations/Sum', [sub '/Sum_Int_q'], 'Inputs', '+++');
    add_line(sub, 'IntState_d/1',  'Sum_Int_d/1');
    add_line(sub, 'KiTs_d/1',      'Sum_Int_d/2');
    add_line(sub, 'Gain_CVCR_d/1', 'Sum_Int_d/3');
    add_line(sub, 'IntState_q/1',  'Sum_Int_q/1');
    add_line(sub, 'KiTs_q/1',      'Sum_Int_q/2');
    add_line(sub, 'Gain_CVCR_q/1', 'Sum_Int_q/3');

    % Raw PI output u_raw = P + I_cand
    add_block('simulink/Math Operations/Sum', [sub '/Sum_PI_d'], 'Inputs', '++');
    add_block('simulink/Math Operations/Sum', [sub '/Sum_PI_q'], 'Inputs', '++');
    add_line(sub, 'Kp_d/1',      'Sum_PI_d/1');
    add_line(sub, 'Sum_Int_d/1', 'Sum_PI_d/2');
    add_line(sub, 'Kp_q/1',      'Sum_PI_q/1');
    add_line(sub, 'Sum_Int_q/1', 'Sum_PI_q/2');

    % Decoupling + BEMF feedforward subsystem
    dec_sub = [sub '/Decoupling_BEMF'];
    build_decoupling_subsys(dec_sub);
    add_line(sub, 'id_meas/1', 'Decoupling_BEMF/1');
    add_line(sub, 'iq_meas/1', 'Decoupling_BEMF/2');
    add_line(sub, 'omega_e/1', 'Decoupling_BEMF/3');

    % Unclamped voltages: vd_u = u_d_raw - dec_vd; vq_u = u_q_raw + dec_vq + dec_bemf
    add_block('simulink/Math Operations/Sum', [sub '/Sum_Vd_Unclamped'], 'Inputs', '+-');
    add_block('simulink/Math Operations/Sum', [sub '/Sum_Vq_Unclamped'], 'Inputs', '++');
    add_line(sub, 'Sum_PI_d/1',        'Sum_Vd_Unclamped/1');
    add_line(sub, 'Decoupling_BEMF/1', 'Sum_Vd_Unclamped/2');
    add_line(sub, 'Sum_PI_q/1',        'Sum_Vq_Unclamped/1');
    add_line(sub, 'Decoupling_BEMF/2', 'Sum_Vq_Unclamped/2');

    % d-priority voltage circle clamp subsystem
    clamp_sub = [sub '/Voltage_Circle_Clamp'];
    build_voltage_clamp_subsys(clamp_sub);
    add_line(sub, 'Sum_Vd_Unclamped/1', 'Voltage_Circle_Clamp/1');
    add_line(sub, 'Sum_Vq_Unclamped/1', 'Voltage_Circle_Clamp/2');

    % Outputs
    add_line(sub, 'Voltage_Circle_Clamp/1', 'vd_cmd/1');
    add_line(sub, 'Voltage_Circle_Clamp/2', 'vq_cmd/1');

    % Back-calculation anti-windup:
    %   I_d_aw = (vd_cmd + dec_vd) - p_d
    %   I_q_aw = (vq_cmd - (dec_vq + dec_bemf)) - p_q
    add_block('simulink/Math Operations/Sum', [sub '/BackCalc_d'], 'Inputs', '++-');
    add_line(sub, 'Voltage_Circle_Clamp/1', 'BackCalc_d/1');
    add_line(sub, 'Decoupling_BEMF/1',      'BackCalc_d/2');
    add_line(sub, 'Kp_d/1',                 'BackCalc_d/3');

    add_block('simulink/Math Operations/Sum', [sub '/BackCalc_q'], 'Inputs', '+--');
    add_line(sub, 'Voltage_Circle_Clamp/2', 'BackCalc_q/1');
    add_line(sub, 'Decoupling_BEMF/2',      'BackCalc_q/2');
    add_line(sub, 'Kp_q/1',                 'BackCalc_q/3');

    % Switchable anti-windup (aw_en = 1 -> back-calc, aw_en = 0 -> raw integral)
    add_block('simulink/Sources/Constant', [sub '/Const_AW'], 'Value', 'aw_en', 'SampleTime', 'Ts');
    add_block('simulink/Signal Routing/Switch', [sub '/Switch_AW_d'], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');
    add_block('simulink/Signal Routing/Switch', [sub '/Switch_AW_q'], ...
        'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');

    add_line(sub, 'BackCalc_d/1',  'Switch_AW_d/1');
    add_line(sub, 'Const_AW/1',    'Switch_AW_d/2');
    add_line(sub, 'Sum_Int_d/1',   'Switch_AW_d/3');
    add_line(sub, 'Switch_AW_d/1', 'IntState_d/1');

    add_line(sub, 'BackCalc_q/1',  'Switch_AW_q/1');
    add_line(sub, 'Const_AW/1',    'Switch_AW_q/2');
    add_line(sub, 'Sum_Int_q/1',   'Switch_AW_q/3');
    add_line(sub, 'Switch_AW_q/1', 'IntState_q/1');
end

function build_decoupling_subsys(sub)
    add_block('simulink/Ports & Subsystems/Subsystem', sub);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Ports & Subsystems/In1', [sub '/id_meas']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/iq_meas']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/omega_e']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/dec_vd']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/dec_vq_total']);

    % dec_vd = dec_en * iq * omega_e * Lq_nom
    add_block('simulink/Math Operations/Product', [sub '/Prod_iq_we']);
    add_block('simulink/Math Operations/Gain', [sub '/Gain_Lq'], 'Gain', 'dec_en * Lq_nom');
    add_line(sub, 'iq_meas/1', 'Prod_iq_we/1');
    add_line(sub, 'omega_e/1', 'Prod_iq_we/2');
    add_line(sub, 'Prod_iq_we/1', 'Gain_Lq/1');
    add_line(sub, 'Gain_Lq/1', 'dec_vd/1');

    % dec_vq = dec_en * id * omega_e * Ld_nom; dec_bemf = bemf_en * omega_e * flux_nom
    add_block('simulink/Math Operations/Product', [sub '/Prod_id_we']);
    add_block('simulink/Math Operations/Gain', [sub '/Gain_Ld'], 'Gain', 'dec_en * Ld_nom');
    add_block('simulink/Math Operations/Gain', [sub '/Gain_Flux'], 'Gain', 'bemf_en * flux_nom');
    add_block('simulink/Math Operations/Sum', [sub '/Sum_DecQ'], 'Inputs', '++');
    add_line(sub, 'id_meas/1', 'Prod_id_we/1');
    add_line(sub, 'omega_e/1', 'Prod_id_we/2');
    add_line(sub, 'Prod_id_we/1', 'Gain_Ld/1');
    add_line(sub, 'omega_e/1', 'Gain_Flux/1');
    add_line(sub, 'Gain_Ld/1', 'Sum_DecQ/1');
    add_line(sub, 'Gain_Flux/1', 'Sum_DecQ/2');
    add_line(sub, 'Sum_DecQ/1', 'dec_vq_total/1');
end

function build_voltage_clamp_subsys(sub)
% d-priority voltage circle clamp (exact match to chain_current.rs:124-131):
%   vd = clamp(vd_u, -V_max, +V_max)
%   max_vq = sqrt(max(0, V_max^2 - vd^2))
%   vq = clamp(vq_u, -max_vq, +max_vq)
    add_block('simulink/Ports & Subsystems/Subsystem', sub);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Ports & Subsystems/In1', [sub '/vd_u']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/vq_u']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/vd_v']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/vq_v']);

    add_block('simulink/Discontinuities/Saturation', [sub '/Sat_Vd'], ...
        'UpperLimit', 'V_max', 'LowerLimit', '-V_max');
    add_block('simulink/Math Operations/Math Function', [sub '/Vd_Sq'], 'Operator', 'square');
    add_block('simulink/Sources/Constant', [sub '/Vmax_Sq'], 'Value', 'V_max^2', 'SampleTime', 'Ts');
    add_block('simulink/Math Operations/Sum', [sub '/Rem_V2'], 'Inputs', '+-');
    add_block('simulink/Sources/Constant', [sub '/Zero_Const'], 'Value', '0', 'SampleTime', 'Ts');
    add_block('simulink/Math Operations/MinMax', [sub '/Max_Zero'], 'Function', 'max', 'Inputs', '2');
    add_block('simulink/Math Operations/Sqrt', [sub '/Max_Vq']);
    add_block('simulink/Math Operations/Gain', [sub '/Neg_Max_Vq'], 'Gain', '-1');
    add_block('simulink/Discontinuities/Saturation Dynamic', [sub '/Sat_Vq']);

    add_line(sub, 'vd_u/1', 'Sat_Vd/1');
    add_line(sub, 'Sat_Vd/1', 'vd_v/1');
    add_line(sub, 'Sat_Vd/1', 'Vd_Sq/1');
    add_line(sub, 'Vmax_Sq/1', 'Rem_V2/1');
    add_line(sub, 'Vd_Sq/1', 'Rem_V2/2');
    add_line(sub, 'Rem_V2/1', 'Max_Zero/1');
    add_line(sub, 'Zero_Const/1', 'Max_Zero/2');
    add_line(sub, 'Max_Zero/1', 'Max_Vq/1');
    add_line(sub, 'Max_Vq/1', 'Neg_Max_Vq/1');
    add_line(sub, 'Max_Vq/1', 'Sat_Vq/1');      % upper limit
    add_line(sub, 'vq_u/1', 'Sat_Vq/2');        % signal
    add_line(sub, 'Neg_Max_Vq/1', 'Sat_Vq/3');  % lower limit
    add_line(sub, 'Sat_Vq/1', 'vq_v/1');
end

function build_pwm_inverter_subsystem(sub)
% Models exact computational/OCPE latch delay + ZOH + optional 200ns deadtime drop:
%   pwm_delay_half_ticks = 2 -> 1.0Ts latch + 0.5Ts ZOH = 1.5Ts total (OCPE=1)
%   pwm_delay_half_ticks = 1 -> 0.5Ts latch + 0.5Ts ZOH = 1.0Ts total (Early-PWM)
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', [500 70 670 230]);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Ports & Subsystems/In1', [sub '/vd_cmd']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/vq_cmd']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/id_true']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/iq_true']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/vd_inv']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/vq_inv']);

    % Exact half-tick Rate Transition (zero added delay) + discrete Delay
    add_block('simulink/Signal Attributes/Rate Transition', [sub '/RT_d'], ...
        'OutPortSampleTime', 'Ts/2', 'Integrity', 'off', 'Deterministic', 'off');
    add_block('simulink/Signal Attributes/Rate Transition', [sub '/RT_q'], ...
        'OutPortSampleTime', 'Ts/2', 'Integrity', 'off', 'Deterministic', 'off');
    add_block('simulink/Discrete/Delay', [sub '/PWM_Delay_d'], ...
        'DelayLengthSource', 'Dialog', 'DelayLength', 'pwm_delay_half_ticks', ...
        'InitialCondition', '0', 'SampleTime', 'Ts/2');
    add_block('simulink/Discrete/Delay', [sub '/PWM_Delay_q'], ...
        'DelayLengthSource', 'Dialog', 'DelayLength', 'pwm_delay_half_ticks', ...
        'InitialCondition', '0', 'SampleTime', 'Ts/2');
    add_block('simulink/Discrete/Zero-Order Hold', [sub '/Hold_d'], 'SampleTime', 'Ts/2');
    add_block('simulink/Discrete/Zero-Order Hold', [sub '/Hold_q'], 'SampleTime', 'Ts/2');

    % Smooth-sign deadtime drop: dt_en * V_dt_dq * clamp(i / i_dt_smooth, -1, 1)
    add_block('simulink/Math Operations/Gain', [sub '/Norm_Id'], 'Gain', '1 / i_dt_smooth');
    add_block('simulink/Discontinuities/Saturation', [sub '/SmoothSign_d'], 'UpperLimit', '1', 'LowerLimit', '-1');
    add_block('simulink/Math Operations/Gain', [sub '/Vdt_d'], 'Gain', 'dt_en * V_dt_dq');

    add_block('simulink/Math Operations/Gain', [sub '/Norm_Iq'], 'Gain', '1 / i_dt_smooth');
    add_block('simulink/Discontinuities/Saturation', [sub '/SmoothSign_q'], 'UpperLimit', '1', 'LowerLimit', '-1');
    add_block('simulink/Math Operations/Gain', [sub '/Vdt_q'], 'Gain', 'dt_en * V_dt_dq');

    add_block('simulink/Math Operations/Sum', [sub '/Sum_Vd_Inv'], 'Inputs', '+-');
    add_block('simulink/Math Operations/Sum', [sub '/Sum_Vq_Inv'], 'Inputs', '+-');

    add_line(sub, 'vd_cmd/1', 'RT_d/1');
    add_line(sub, 'RT_d/1', 'PWM_Delay_d/1');
    add_line(sub, 'PWM_Delay_d/1', 'Hold_d/1');
    add_line(sub, 'Hold_d/1', 'Sum_Vd_Inv/1');
    add_line(sub, 'id_true/1', 'Norm_Id/1');
    add_line(sub, 'Norm_Id/1', 'SmoothSign_d/1');
    add_line(sub, 'SmoothSign_d/1', 'Vdt_d/1');
    add_line(sub, 'Vdt_d/1', 'Sum_Vd_Inv/2');
    add_line(sub, 'Sum_Vd_Inv/1', 'vd_inv/1');

    add_line(sub, 'vq_cmd/1', 'RT_q/1');
    add_line(sub, 'RT_q/1', 'PWM_Delay_q/1');
    add_line(sub, 'PWM_Delay_q/1', 'Hold_q/1');
    add_line(sub, 'Hold_q/1', 'Sum_Vq_Inv/1');
    add_line(sub, 'iq_true/1', 'Norm_Iq/1');
    add_line(sub, 'Norm_Iq/1', 'SmoothSign_q/1');
    add_line(sub, 'SmoothSign_q/1', 'Vdt_q/1');
    add_line(sub, 'Vdt_q/1', 'Sum_Vq_Inv/2');
    add_line(sub, 'Sum_Vq_Inv/1', 'vq_inv/1');
end

function build_pmsm_plant_subsystem(sub)
% Continuous-time coupled dq PMSM electrical model:
%   di_d/dt = (v_d - R_act*i_d + omega_e*Lq_act*i_q) / Ld_act
%   di_q/dt = (v_q - R_act*i_q - omega_e*Ld_act*i_d - omega_e*flux_act) / Lq_act
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', [740 70 890 230]);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Ports & Subsystems/In1', [sub '/vd']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/vq']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/omega_e']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/id_true']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/iq_true']);

    add_block('simulink/Math Operations/Sum', [sub '/Sum_Ld_did'], 'Inputs', '+-+');
    add_block('simulink/Math Operations/Gain', [sub '/Inv_Ld'], 'Gain', '1 / Ld_act');
    add_block('simulink/Continuous/Integrator', [sub '/Int_id'], 'InitialCondition', '0');
    add_block('simulink/Math Operations/Gain', [sub '/R_d'], 'Gain', 'R_act');

    add_block('simulink/Math Operations/Sum', [sub '/Sum_Lq_diq'], 'Inputs', '+---');
    add_block('simulink/Math Operations/Gain', [sub '/Inv_Lq'], 'Gain', '1 / Lq_act');
    add_block('simulink/Continuous/Integrator', [sub '/Int_iq'], 'InitialCondition', '0');
    add_block('simulink/Math Operations/Gain', [sub '/R_q'], 'Gain', 'R_act');

    % Cross-coupling & BEMF
    add_block('simulink/Math Operations/Product', [sub '/Prod_we_iq']);
    add_block('simulink/Math Operations/Gain', [sub '/Lq_coup'], 'Gain', 'Lq_act');

    add_block('simulink/Math Operations/Product', [sub '/Prod_we_id']);
    add_block('simulink/Math Operations/Gain', [sub '/Ld_coup'], 'Gain', 'Ld_act');
    add_block('simulink/Math Operations/Gain', [sub '/Flux_BEMF'], 'Gain', 'flux_act');

    % d-axis loop
    add_line(sub, 'vd/1', 'Sum_Ld_did/1');
    add_line(sub, 'R_d/1', 'Sum_Ld_did/2');
    add_line(sub, 'Lq_coup/1', 'Sum_Ld_did/3');
    add_line(sub, 'Sum_Ld_did/1', 'Inv_Ld/1');
    add_line(sub, 'Inv_Ld/1', 'Int_id/1');
    add_line(sub, 'Int_id/1', 'R_d/1');
    add_line(sub, 'Int_id/1', 'id_true/1');

    % q-axis loop
    add_line(sub, 'vq/1', 'Sum_Lq_diq/1');
    add_line(sub, 'R_q/1', 'Sum_Lq_diq/2');
    add_line(sub, 'Ld_coup/1', 'Sum_Lq_diq/3');
    add_line(sub, 'Flux_BEMF/1', 'Sum_Lq_diq/4');
    add_line(sub, 'Sum_Lq_diq/1', 'Inv_Lq/1');
    add_line(sub, 'Inv_Lq/1', 'Int_iq/1');
    add_line(sub, 'Int_iq/1', 'R_q/1');
    add_line(sub, 'Int_iq/1', 'iq_true/1');

    % Coupling connections
    add_line(sub, 'omega_e/1', 'Prod_we_iq/1');
    add_line(sub, 'Int_iq/1', 'Prod_we_iq/2');
    add_line(sub, 'Prod_we_iq/1', 'Lq_coup/1');

    add_line(sub, 'omega_e/1', 'Prod_we_id/1');
    add_line(sub, 'Int_id/1', 'Prod_we_id/2');
    add_line(sub, 'Prod_we_id/1', 'Ld_coup/1');

    add_line(sub, 'omega_e/1', 'Flux_BEMF/1');
end

function build_adc_subsystem(sub)
% 20 kHz ADC sampling + switchable 3 mA Gaussian noise + 2.25 mA/LSB quantizer
% + switchable 1.5 kHz first-order feedback LPF (YHorizon-JM comparison).
    add_block('simulink/Ports & Subsystems/Subsystem', sub, 'Position', [500 300 670 400]);
    Simulink.SubSystem.deleteContents(sub);

    add_block('simulink/Ports & Subsystems/In1', [sub '/id_true']);
    add_block('simulink/Ports & Subsystems/In1', [sub '/iq_true']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/id_meas']);
    add_block('simulink/Ports & Subsystems/Out1', [sub '/iq_meas']);

    add_block('simulink/Sources/Constant', [sub '/Const_Quant'], 'Value', 'quant_en', 'SampleTime', 'Ts');
    add_block('simulink/Sources/Constant', [sub '/Const_LPF'],   'Value', 'lpf_en',   'SampleTime', 'Ts');

    axes = {'d', 'q'};
    seeds = {'101', '202'};
    for idx = 1:2
        ax = axes{idx};
        add_block('simulink/Discrete/Zero-Order Hold', [sub '/ZOH_' ax], 'SampleTime', 'Ts');
        add_block('simulink/Sources/Random Number', [sub '/Noise_' ax], ...
            'Mean', '0', 'Variance', 'adc_sigma_A^2', 'Seed', seeds{idx}, 'SampleTime', 'Ts');
        add_block('simulink/Math Operations/Gain', [sub '/NoiseEn_' ax], 'Gain', 'noise_en');
        add_block('simulink/Math Operations/Sum', [sub '/Sum_Noise_' ax], 'Inputs', '++');
        add_block('simulink/Discontinuities/Quantizer', [sub '/Quant_' ax], ...
            'QuantizationInterval', 'sox_lsb', 'SampleTime', 'Ts');
        add_block('simulink/Signal Routing/Switch', [sub '/Sw_Quant_' ax], ...
            'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');

        % 1st-order discrete LPF: y[k] = y[k-1] + alpha*(x[k] - y[k-1])
        add_block('simulink/Discrete/Unit Delay', [sub '/LPF_State_' ax], 'SampleTime', 'Ts', 'InitialCondition', '0');
        add_block('simulink/Math Operations/Sum', [sub '/LPF_Diff_' ax], 'Inputs', '+-');
        add_block('simulink/Math Operations/Gain', [sub '/LPF_Alpha_' ax], 'Gain', 'alpha_lpf');
        add_block('simulink/Math Operations/Sum', [sub '/LPF_Sum_' ax], 'Inputs', '++');
        add_block('simulink/Signal Routing/Switch', [sub '/Sw_LPF_' ax], ...
            'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');

        add_line(sub, ['i' ax '_true/1'],    ['ZOH_' ax '/1']);
        add_line(sub, ['ZOH_' ax '/1'],      ['Sum_Noise_' ax '/1']);
        add_line(sub, ['Noise_' ax '/1'],    ['NoiseEn_' ax '/1']);
        add_line(sub, ['NoiseEn_' ax '/1'],  ['Sum_Noise_' ax '/2']);
        add_line(sub, ['Sum_Noise_' ax '/1'], ['Quant_' ax '/1']);
        add_line(sub, ['Quant_' ax '/1'],     ['Sw_Quant_' ax '/1']);
        add_line(sub, 'Const_Quant/1',        ['Sw_Quant_' ax '/2']);
        add_line(sub, ['Sum_Noise_' ax '/1'], ['Sw_Quant_' ax '/3']);

        add_line(sub, ['Sw_Quant_' ax '/1'],  ['LPF_Diff_' ax '/1']);
        add_line(sub, ['LPF_State_' ax '/1'], ['LPF_Diff_' ax '/2']);
        add_line(sub, ['LPF_Diff_' ax '/1'],  ['LPF_Alpha_' ax '/1']);
        add_line(sub, ['LPF_State_' ax '/1'], ['LPF_Sum_' ax '/1']);
        add_line(sub, ['LPF_Alpha_' ax '/1'], ['LPF_Sum_' ax '/2']);
        add_line(sub, ['LPF_Sum_' ax '/1'],   ['LPF_State_' ax '/1']);

        add_line(sub, ['LPF_Sum_' ax '/1'],   ['Sw_LPF_' ax '/1']);
        add_line(sub, 'Const_LPF/1',          ['Sw_LPF_' ax '/2']);
        add_line(sub, ['Sw_Quant_' ax '/1'],  ['Sw_LPF_' ax '/3']);
        add_line(sub, ['Sw_LPF_' ax '/1'],    ['i' ax '_meas/1']);
    end
end
