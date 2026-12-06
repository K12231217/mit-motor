function row = telemetry_block(n, code_a, code_b, code_c, da, db, dc, ia, ib, ic, wm_e, p)
%TELEMETRY_BLOCK One 20 kHz trace row, aggregated from every 250 ns sample.
%
%   p = [n_pwm adc_mid tls_cal_dmax rail_low rail_high ts]
%
%   row = [code_a code_b code_c flags mean_abc(3) mean_dq(2) minmax_abc(6)
%          minmax_dq(4) duty_abc(3)]
%
%   flags bit0..2 = duty_k <= tls_cal_dmax, bit3 = any raw code outside
%   [rail_low, rail_high]; other bits are zero for a raw switching export.

persistent s_a s_b s_c s_d s_q
persistent lo_a hi_a lo_b hi_b lo_c hi_c lo_d hi_d lo_q hi_q
persistent held theta_acc
if isempty(held)
    held = [0.0, 0.0, 0.0, 0.0, zeros(1, 15), 0.5, 0.5, 0.5];
end
if isempty(theta_acc)
    theta_acc = 0.0;
end
if isempty(s_a)
    s_a = 0.0; s_b = 0.0; s_c = 0.0; s_d = 0.0; s_q = 0.0;
    lo_a = inf; hi_a = -inf; lo_b = inf; hi_b = -inf;
    lo_c = inf; hi_c = -inf; lo_d = inf; hi_d = -inf; lo_q = inf; hi_q = -inf;
end

N = p(1);
adc_mid = p(2);
tls_cal_dmax = p(3);
rail_low = p(4);
rail_high = p(5);
ts = p(6);

n0 = double(n);
if n0 == 0
    s_a = 0.0; s_b = 0.0; s_c = 0.0; s_d = 0.0; s_q = 0.0;
    lo_a = inf; hi_a = -inf; lo_b = inf; hi_b = -inf;
    lo_c = inf; hi_c = -inf; lo_d = inf; hi_d = -inf; lo_q = inf; hi_q = -inf;
end

theta_e = mod(theta_acc, 6.283185307179586);
theta_acc = theta_acc + wm_e * ts;
s = sin(theta_e);
co = cos(theta_e);
i_alpha = ia;
i_beta = 0.5773502691896258 * (ia + 2.0 * ib);
i_d = co * i_alpha + s * i_beta;
i_q = co * i_beta - s * i_alpha;

s_a = s_a + ia; s_b = s_b + ib; s_c = s_c + ic;
s_d = s_d + i_d; s_q = s_q + i_q;
lo_a = min(lo_a, ia); hi_a = max(hi_a, ia);
lo_b = min(lo_b, ib); hi_b = max(hi_b, ib);
lo_c = min(lo_c, ic); hi_c = max(hi_c, ic);
lo_d = min(lo_d, i_d); hi_d = max(hi_d, i_d);
lo_q = min(lo_q, i_q); hi_q = max(hi_q, i_q);

if n0 == N - 1
    flags = 0;
    if da <= tls_cal_dmax
        flags = flags + 1;
    end
    if db <= tls_cal_dmax
        flags = flags + 2;
    end
    if dc <= tls_cal_dmax
        flags = flags + 4;
    end
    if code_a < rail_low || code_b < rail_low || code_c < rail_low || ...
            code_a > rail_high || code_b > rail_high || code_c > rail_high
        flags = flags + 8;
    end
    held = [code_a, code_b, code_c, flags, ...
            s_a / N, s_b / N, s_c / N, s_d / N, s_q / N, ...
            lo_a, hi_a, lo_b, hi_b, lo_c, hi_c, ...
            lo_d, hi_d, lo_q, hi_q, da, db, dc];
end

row = held;
end
