function [Kp, Ki, code] = adaptive_gains(Kp, Ki, e_k, z_k, G_k, e_next, hold_k, A)
% One gradient step on L = 0.5*e(k+1)^2 for the speed PI gains.
%   iq(k) = Kp*e(k) + Ki*z(k)  ->  d iq/dKp = e(k),  d iq/dKi = z(k)
%   d e(k+1)/d iq(k) = -G(k)   (G from the ELM Jacobian)
%   Kp <- Kp + eta_p * e(k+1) * G(k) * e(k)
%   Ki <- Ki + eta_i * e(k+1) * G(k) * z(k)
% The step is limited per sample and the gains are kept inside bounds.
% hold_k ~= 0 means the update is skipped (code = hold_k).
% code: 0 updated, 1 command clipped, 2 voltage limited, 3 bad Jacobian,
%       4 regressor outside training range, 6 gain at a bound

if hold_k ~= 0
    code = hold_k;
    return
end

dKp = A.eta_p * e_next * G_k * e_k;
dKi = A.eta_i * e_next * G_k * z_k;

dKp = min(max(dKp, -A.dKp_max), A.dKp_max);
dKi = min(max(dKi, -A.dKi_max), A.dKi_max);

Kp_new = min(max(Kp + dKp, A.Kp_min), A.Kp_max);
Ki_new = min(max(Ki + dKi, A.Ki_min), A.Ki_max);

code = 0;
if (Kp_new ~= Kp + dKp) || (Ki_new ~= Ki + dKi)
    code = 6;
end

Kp = Kp_new;
Ki = Ki_new;

end
