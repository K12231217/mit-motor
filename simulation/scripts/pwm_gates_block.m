function [g, ha, la] = pwm_gates_block(n, da, db, dc, n_pwm)
%PWM_GATES_BLOCK 20 kHz centre-aligned carrier with exact 500 ns deadtime.
%
%   n       : 0..n_pwm-1 power-stage counter (low-side valley at 0)
%   da..dc  : high-side duties from the 20 kHz controller, [0, D_MAX]
%   n_pwm   : power steps per PWM period (200)
%
%   g  : six gate pulses [Ha La Hb Lb Hc Lc] for the SPS bridge
%   ha : high-side gate of phase A (zoom)
%   la : low-side gate of phase A (zoom)
%
%   H_k is ON while carrier > 1 - duty_k, so the low-side switches conduct
%   around the valley.  Every gate gets a two-step (500 ns) turn-on delay;
%   turn-off is immediate, so both devices of a leg are OFF for 500 ns on
%   every edge.  Gates only depend on n and the duties, never on currents.

persistent hist1 hist2
if isempty(hist1)
    hist1 = false(1, 3);
end
if isempty(hist2)
    hist2 = false(1, 3);
end

n = double(n);
carrier = 1.0 - abs(2.0 * (n / n_pwm) - 1.0);
rh = [carrier > 1.0 - da, carrier > 1.0 - db, carrier > 1.0 - dc];
gh = rh & (hist1 > 0) & (hist2 > 0);
gl = (~rh) & (hist1 == 0) & (hist2 == 0);
hist2 = hist1;
hist1 = rh;

g = double([gh(1), gl(1), gh(2), gl(2), gh(3), gl(3)]);
ha = double(gh(1));
la = double(gl(1));
end
