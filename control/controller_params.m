function C = controller_params(P)
% Controller settings for the current loop and the speed loop.
% All values are computed from the nominal motor parameters in P.

C.Ts       = P.Ts;          % current loop / plant step [s]
C.Ts_speed = P.Ts_speed;    % speed loop step [s]
C.N_speed  = P.N_speed;

% nominal parameters known by the controller (used for decoupling)
C.Ld    = P.Ld;
C.Lq    = P.Lq;
C.Rs    = P.Rs;
C.psi_f = P.psi_f;

% current PI: plant 1/(L s + R), PI zero cancels the electrical pole
% closed loop becomes wc_c/(s + wc_c)
C.wc_c = 2*pi*500;                  % current loop bandwidth [rad/s]
C.Kp_c = P.Lq * C.wc_c;             % [V/A]
C.Ki_c = P.Rs * C.wc_c;             % [V/(A s)]

% speed PI: plant Kt/(J s), crossover at wc_s, PI zero at wc_s/4
C.wc_s = 150;                       % speed loop crossover [rad/s]
C.Kp_s = P.J * C.wc_s / P.Kt;       % [A/(rad/s)]
C.Ki_s = C.Kp_s * C.wc_s / 4;       % [A/(rad/s s)] = [A/rad]

C.id_ref = 0;                       % no field weakening
C.iq_lim = P.iq_max;                % common q-axis current command limit [A]

end
