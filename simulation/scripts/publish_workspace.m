function publish_workspace(cfg, sc)
%PUBLISH_WORKSPACE Publish the base-workspace parameters the .slx resolves.
%
%   publish_workspace(cfg, sc) where sc has fields:
%     speed_rpm, iq_ref, id_ref, S (1x3), off (1x3), sigma, seed, stop_time

p = cfg.json;
vals = struct();

vals.par_ts = cfg.Ts;
vals.par_t_power = cfg.T_power;
vals.par_n_pwm = cfg.n_pwm;
vals.par_n_sample = cfg.n_sample;
vals.par_deadtime_steps = cfg.deadtime_steps;
vals.par_kp = cfg.kp;
vals.par_ki = cfg.ki;
vals.par_ld = p.l_h;
vals.par_l_h = p.l_h;
vals.par_ld_h = p.l_h;
vals.par_lq_h = p.l_h;
vals.par_r_ohm = p.r_ohm;
vals.par_pole_pairs = p.pole_pairs;
vals.par_J = p.rotor_inertia_kg_m2;
vals.par_lq = p.l_h;
vals.par_flux = p.flux_wb;
vals.par_max_vpb = p.max_volts_per_vbus;
vals.par_pwm_arr = p.pwm_arr;
vals.par_dmax = p.d_max;
vals.par_adc_mid = p.adc_midscale_code;
vals.par_adc_max = p.adc_full_scale_code - 1;
vals.par_ctrl = [p.adc_midscale_code, p.sox_amps_per_lsb, sc.id_ref, sc.iq_ref, ...
    cfg.kp, cfg.ki, p.l_h, p.l_h, p.flux_wb, p.max_volts_per_vbus, ...
    p.pwm_arr, p.d_max, cfg.Ts];
vals.par_sense = [cfg.n_sample, sc.S(1), sc.S(2), sc.S(3), ...
    sc.off(1), sc.off(2), sc.off(3), cfg.rc_alpha, sc.sigma, sc.seed, ...
    p.adc_midscale_code, p.adc_full_scale_code - 1, p.sox_amps_per_lsb];
vals.par_tel = [cfg.n_pwm, p.adc_midscale_code, p.tls_cal_d_max, ...
    p.tls_rail_low_code, p.tls_rail_high_code, cfg.T_power];
vals.par_amps_per_lsb = p.sox_amps_per_lsb;
vals.par_rc_alpha = cfg.rc_alpha;
vals.par_tls_cal_dmax = p.tls_cal_d_max;
vals.par_rail_low = p.tls_rail_low_code;
vals.par_rail_high = p.tls_rail_high_code;
vals.par_s = sc.S(:).';
vals.par_off = sc.off(:).';
vals.par_noise_sigma = sc.sigma;
vals.par_noise_seed = sc.seed;
vals.par_id_ref = sc.id_ref;
vals.par_iq_ref = sc.iq_ref;
vals.par_vbus = p.vbus_nominal_v;
vals.par_stop_time = sc.stop_time;
vals.par_speed_rpm = sc.speed_rpm;
vals.wm_mech_rad_s = sc.speed_rpm * 2.0 * pi / 60.0;
vals.wm_electrical_rad_s = vals.wm_mech_rad_s * p.pole_pairs;

names = fieldnames(vals);
for k = 1:numel(names)
    assignin('base', names{k}, vals.(names{k}));
end
end
