function [da, db, dc, id, iq, vd, vq] = foc_ctrl_block(n, code_a, code_b, code_c, wm_e, vbus, p)
%FOC_CTRL_BLOCK 20 kHz current loop, evaluated every 200 power steps.
%
%   Runs inside the 250 ns power-stage block (single-rate model) and recomputes
%   the FOC law only when n == 0, i.e. once per 50 us PWM period.  The codes
%   already hold the sample taken at the previous valley + 2.5 us, so the
%   controller consumes exactly one period of delay, like the firmware ISR.
%
%   p = [adc_mid amps_per_lsb id_ref iq_ref kp ki ld lq flux max_vpb
%        pwm_arr dmax ts]
%
%   build_switch_drive.m appends foc_ctrl_step.m as a local function, so the
%   parity test and the Simulink block execute the same source.

persistent integ theta_acc
persistent da_h db_h dc_h id_h iq_h vd_h vq_h
if isempty(integ)
    integ = [0.0, 0.0];
end
if isempty(theta_acc)
    theta_acc = 0.0;
end
if isempty(da_h)
    da_h = 0.5; db_h = 0.5; dc_h = 0.5;
    id_h = 0.0; iq_h = 0.0; vd_h = 0.0; vq_h = 0.0;
end

adc_mid = p(1); amps = p(2); id_ref = p(3); iq_ref = p(4);
kp = p(5); ki = p(6); ld = p(7); lq = p(8); flux = p(9);
max_vpb = p(10); pwm_arr = p(11); dmax = p(12); ts = p(13);

if double(n) == 0.0
    i_a = (code_a - adc_mid) * amps;
    i_b = (code_b - adc_mid) * amps;
    i_c = (code_c - adc_mid) * amps;
    theta_e = mod(theta_acc, 6.283185307179586);
    [out, integ] = foc_ctrl_step([i_a, i_b, i_c], theta_e, wm_e, vbus, ...
        id_ref, iq_ref, integ, kp, ki, ld, lq, flux, max_vpb, pwm_arr, ...
        dmax, ts);
    theta_acc = theta_acc + wm_e * ts;
    da_h = out(1); db_h = out(2); dc_h = out(3);
    id_h = out(4); iq_h = out(5); vd_h = out(6); vq_h = out(7);
end

da = da_h;
db = db_h;
dc = dc_h;
id = id_h;
iq = iq_h;
vd = vd_h;
vq = vq_h;
end
