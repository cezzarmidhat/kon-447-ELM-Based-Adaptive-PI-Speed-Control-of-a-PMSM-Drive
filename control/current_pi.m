function [v, st, vsat] = current_pi(id_ref, iq_ref, id, iq, w_m, st, C, P)
% dq current PI with cross-coupling cancellation and back-EMF feed-forward.
% st.zd, st.zq : integrals of the current errors [A s]
% Voltage limit is applied to the vector: sqrt(vd^2 + vq^2) <= Vmax.
% Anti-windup: if the vector is limited, the integrators keep their old
% values (conditional integration / clamping).

w_e = P.p * w_m;

ed = id_ref - id;
eq = iq_ref - iq;

zd = st.zd + C.Ts * ed;
zq = st.zq + C.Ts * eq;

% feed-forward terms, signs taken from pmsm_dq.m
vd_ff = -w_e * C.Lq * iq;
vq_ff =  w_e * (C.Ld * id + C.psi_f);

vd = C.Kp_c * ed + C.Ki_c * zd + vd_ff;
vq = C.Kp_c * eq + C.Ki_c * zq + vq_ff;

vmag = sqrt(vd^2 + vq^2);
if vmag > P.Vmax
    v = [vd; vq] * (P.Vmax / vmag);
    vsat = true;
else
    v = [vd; vq];
    vsat = false;
    st.zd = zd;
    st.zq = zq;
end

end
