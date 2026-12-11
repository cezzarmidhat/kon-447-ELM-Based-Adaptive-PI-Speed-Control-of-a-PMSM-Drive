function dx = pmsm_dq(x, u, TL, P)

id   = x(1);
iq   = x(2);
w_m  = x(3);

vd = u(1);
vq = u(2);

w_e = P.p * w_m;

% electrical equations that gives the change in direct axis and the quadrature axis currents

d_id = (vd - P.Rs*id + w_e*P.Lq*iq) / P.Ld;
d_iq = (vq - P.Rs*iq - w_e*P.Ld*id - w_e*P.psi_f) / P.Lq;

% mechanical equations

Te    = 1.5 * P.p * (P.psi_f*iq + (P.Ld - P.Lq)*id*iq);
dw_m  = (Te - TL - P.B*w_m) / P.J;
dth_m = w_m;

%state derivative vector

dx = [d_id; d_iq; dw_m; dth_m];

end