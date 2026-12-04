function [out, integ_next] = foc_ctrl_step(i_abc, theta_e, wm_e, vbus, ...
        id_ref, iq_ref, integ, kp, ki, ld, lq, flux, max_vpb, pwm_arr, d_max, dt)
%FOC_CTRL_STEP One 20 kHz current-loop tick, bit-for-bit with foc-fast-core.
%
%   [out, integ_next] = foc_ctrl_step(i_abc, theta_e, wm_e, vbus, id_ref, ...
%       iq_ref, integ, kp, ki, ld, lq, flux, max_vpb, pwm_arr, d_max, dt)
%
%   Mirrors software/foc-fast-core chain_current + chain_foc + chain_svpwm:
%     amplitude-invariant Clarke, Park, PI (kp=L*BW, ki=R*BW), cross
%     decoupling, BEMF feed-forward, d-axis-priority circular clamp,
%     back-calculation anti-windup, integer 7-segment SVPWM clamped to D_MAX.
%
%   out = [duty_a duty_b duty_c i_d i_q v_d v_q]
%   integ is the [i_d i_q] integrator state in volts (pure, no persistent).

a = i_abc(1); b = i_abc(2); c = i_abc(3);

% Amplitude-invariant Clarke (no 2/3): |i_ab| = phase peak.
inv_sqrt3 = 0.5773502691896258;
i_alpha = a;
i_beta = inv_sqrt3 * (a + 2.0 * b);

% Park (same convention as software/foc-fast-core/src/motor/chain_foc.rs).
s = sin(theta_e);
co = cos(theta_e);
i_d = co * i_alpha + s * i_beta;
i_q = co * i_beta - s * i_alpha;

% PI with infinite inner limit, then cross-decoupling + BEMF.
e_d = id_ref - i_d;
e_q = iq_ref - i_q;
p_d = kp * e_d;
p_q = kp * e_q;
cand_d = integ(1) + ki * e_d * dt;
cand_q = integ(2) + ki * e_q * dt;
dec_vd = i_q * wm_e * lq;
dec_vq = i_d * wm_e * ld;
dec_bemf = wm_e * flux;

vd_u = p_d + cand_d - dec_vd;
vq_u = p_q + cand_q + dec_vq + dec_bemf;

% d-axis-priority circular clamp at max_volts_per_vbus * vbus.
max_v = max_vpb * vbus;
if vd_u > max_v
    vd = max_v;
elseif vd_u < -max_v
    vd = -max_v;
else
    vd = vd_u;
end
rem2 = max_v * max_v - vd * vd;
if vq_u * vq_u <= rem2
    vq = vq_u;
else
    if rem2 > 0.0
        vq_max = sqrt(rem2);
    else
        vq_max = 0.0;
    end
    if vq_u > vq_max
        vq = vq_max;
    elseif vq_u < -vq_max
        vq = -vq_max;
    else
        vq = vq_u;
    end
end

% Back-calculation onto the PI output side.
integ_next = [ (vd + dec_vd) - p_d, (vq - dec_vq - dec_bemf) - p_q ];

% Inverse Park, then normalize: m = 1.5 * v / vbus.
v_alpha = co * vd - s * vq;
v_beta = s * vd + co * vq;
scale = 1.5 / vbus;
m_alpha = v_alpha * scale;
m_beta = v_beta * scale;

[da, db, dc] = svpwm_counts(m_alpha, m_beta, pwm_arr, d_max);

out = [da, db, dc, i_d, i_q, vd, vq];
end

function [da, db, dc] = svpwm_counts(alpha, beta, pwm_arr, d_max)
% Integer space-vector modulation identical to chain_svpwm::space_vector_pwm.
one_by_sqrt3 = 0.5773502691896258;
two_by_sqrt3 = 1.1547005383792515;
pwm_full = pwm_arr;
max_duty = fix(pwm_full * d_max);

if beta >= 0.0
    if alpha >= 0.0
        if one_by_sqrt3 * beta > alpha
            sector = 2;
        else
            sector = 1;
        end
    else
        if -one_by_sqrt3 * beta > alpha
            sector = 3;
        else
            sector = 2;
        end
    end
else
    if alpha >= 0.0
        if -one_by_sqrt3 * beta > alpha
            sector = 5;
        else
            sector = 6;
        end
    else
        if one_by_sqrt3 * beta > alpha
            sector = 4;
        else
            sector = 5;
        end
    end
end

switch sector
    case 1
        t1 = fix((alpha - one_by_sqrt3 * beta) * pwm_full);
        t2 = fix(two_by_sqrt3 * beta * pwm_full);
        ta = fix((pwm_full + t1 + t2) / 2);
        tb = ta - t1;
        tc = ta - t1 - t2;
    case 2
        t2 = fix((alpha + one_by_sqrt3 * beta) * pwm_full);
        t3 = fix((-alpha + one_by_sqrt3 * beta) * pwm_full);
        tb = fix((pwm_full + t2 + t3) / 2);
        ta = tb - t3;
        tc = tb - t3 - t2;
    case 3
        t3 = fix(two_by_sqrt3 * beta * pwm_full);
        t4 = fix((-alpha - one_by_sqrt3 * beta) * pwm_full);
        tb = fix((pwm_full + t3 + t4) / 2);
        tc = tb - t3;
        ta = tc - t4;
    case 4
        t4 = fix((-alpha + one_by_sqrt3 * beta) * pwm_full);
        t5 = fix(-two_by_sqrt3 * beta * pwm_full);
        tc = fix((pwm_full + t4 + t5) / 2);
        tb = tc - t5;
        ta = tb - t4;
    case 5
        t5 = fix((-alpha - one_by_sqrt3 * beta) * pwm_full);
        t6 = fix((alpha - one_by_sqrt3 * beta) * pwm_full);
        tc = fix((pwm_full + t5 + t6) / 2);
        ta = tc - t5;
        tb = ta - t6;
    otherwise
        t6 = fix(-two_by_sqrt3 * beta * pwm_full);
        t1 = fix((alpha + one_by_sqrt3 * beta) * pwm_full);
        ta = fix((pwm_full + t6 + t1) / 2);
        tc = ta - t1;
        tb = tc - t6;
end

da = clamp_count(ta, max_duty) / pwm_full;
db = clamp_count(tb, max_duty) / pwm_full;
dc = clamp_count(tc, max_duty) / pwm_full;
end

function y = clamp_count(x, max_duty)
if x < 0
    y = 0;
elseif x > max_duty
    y = max_duty;
else
    y = x;
end
end
