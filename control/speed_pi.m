function [iq_cmd, st, info] = speed_pi(e, Kp, Ki, st, Ts, iq_lim)
% Position-form speed PI.
% The integral is updated first and then used in the same sample:
%   z(k)    = z(k-1) + Ts*e(k)
%   iq_raw  = Kp*e(k) + Ki*z(k)
% Anti-windup: if iq_raw is outside the limit and e(k) pushes it further,
% z(k) = z(k-1) is kept (clamping).
% e [rad/s], z [rad], iq [A]

z = st.z + Ts * e;
raw = Kp * e + Ki * z;

if (raw > iq_lim && e > 0) || (raw < -iq_lim && e < 0)
    z = st.z;
    raw = Kp * e + Ki * z;
end

iq_cmd = min(max(raw, -iq_lim), iq_lim);
st.z = z;

info.raw    = raw;
info.z_used = z;
info.clip   = (iq_cmd ~= raw);

end
