function [code_a, code_b, code_c, sox_a, adc_pulse] = sense_block(n, ia, ib, ic, g, p)
%SENSE_BLOCK Low-side shunt, 260 ns RC frontend, 12 bit ADC latch.
%
%   g = [Ha La Hb Lb Hc Lc] gate vector from pwm_gates_block
%   p = [n_sample s_a s_b s_c off_a off_b off_c rc_alpha noise_sigma
%        noise_seed adc_mid adc_max amps_per_lsb]
%
%   While the low-side MOSFET conducts, SOx sees S_k * i_k; while it is off
%   (including the 500 ns deadtime) the shunt input is unbiased (0 A) and the
%   RC decays to zero.  The ADC converts once per PWM period at
%   n == n_sample (valley + 2.5 us) and holds the 12 bit code.

persistent y code lcg
if isempty(y)
    y = [0.0, 0.0, 0.0];
end
if isempty(code)
    code = [p(11), p(11), p(11)];
end
if isempty(lcg)
    lcg = p(10);
end

n_sample = p(1);
s = [p(2), p(3), p(4)];
off = [p(5), p(6), p(7)];
rc_alpha = p(8);
noise_sigma = p(9);
adc_mid = p(11);
adc_max = p(12);
amps_per_lsb = p(13);

gl = [g(2), g(4), g(6)];
x = gl .* s .* [ia, ib, ic];
y = y + (x - y) * rc_alpha;

code_a = code(1);
code_b = code(2);
code_c = code(3);
sox_a = y(1);
adc_pulse = 0;

if double(n) == n_sample
    noise = [0.0, 0.0, 0.0];
    for k = 1:3
        lcg = mod(lcg * 1664525 + 1013904223, 4294967296);
        u = floor(lcg / 256) / 16777216;
        noise(k) = (2.0 * u - 1.0) * noise_sigma * 1.7320508075688772;
    end
    raw = adc_mid + (y + off + noise) / amps_per_lsb;
    code = round(raw);
    for k = 1:3
        if code(k) < 0
            code(k) = 0;
        elseif code(k) > adc_max
            code(k) = adc_max;
        end
    end
    code_a = code(1);
    code_b = code(2);
    code_c = code(3);
    adc_pulse = 1;
end
end
