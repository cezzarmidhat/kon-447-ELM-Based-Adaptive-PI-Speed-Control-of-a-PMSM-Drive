function P = params_pmsm()

% motor parameters (255-CZI48-100)
P.p     = 4;
P.psi_f = 0.098 / (1.5 * P.p * sqrt(2));
P.J     = 0.004057;
P.Rs    = 5e-3;
P.Ld    = 60e-6;
P.Lq    = 60e-6;
P.B     = 2.5e-4;

% limits 
P.Vdc      = 48;
P.Vmax     = P.Vdc / sqrt(3);
P.iq_rated = 100 * sqrt(2);
P.iq_max   = 300 * sqrt(2);
P.w_rated  = 3300 * 2*pi/60;

% derived values
P.Kt = 1.5 * P.p * P.psi_f;

% simulation parameters
P.Ts       = 1e-4;
P.N_speed  = 10;
P.Ts_speed = P.Ts * P.N_speed;

end