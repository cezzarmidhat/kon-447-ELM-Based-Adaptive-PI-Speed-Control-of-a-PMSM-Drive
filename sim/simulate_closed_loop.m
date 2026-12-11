function L = simulate_closed_loop(sc, P, C, ctrl)
% Cascaded FOC simulation used by every controller in the project.
% sc   : scenario (see scenarios.m)
% P    : nominal motor parameters, C : controller settings
% ctrl.mode : 'fixed' or 'adaptive'
% ctrl.M    : ELM model (adaptive mode)
% ctrl.A    : adaptation settings (adaptive mode)
% ctrl.G_const : optional constant G for the gain update (adaptive mode)
% ctrl.d    : optional excitation added to the PI output [A], one value
%             per speed sample (identification runs)
%
% Timing (speed sample k, t_k = (k-1)*Ts_speed):
%   1. read w_meas(k) = w_true(t_k) + noise(k)
%   2. adaptive: update Kp, Ki with e(k) = w_ref(k) - w_meas(k) and the
%      values stored at k-1 (e, z, G, hold)
%   3. speed PI -> iq_ref(k), held for N_speed plant steps
%   4. inner loop, each Ts: current PI with the sampled id, iq, w_m,
%      voltages held for Ts, plant integrated with RK4
% Current and speed sensors are ideal unless sc.noise_sd > 0 (speed only).

Pp = P;
Pp.J = P.J * sc.Jfac;              % plant inertia, controller keeps P.J

Ns = round(sc.T / C.Ts_speed);
Nf = Ns * C.N_speed;
adaptive = strcmp(ctrl.mode, 'adaptive');
if isfield(ctrl, 'd') && ~isempty(ctrl.d)
    d = ctrl.d(:);
else
    d = zeros(Ns, 1);
end

rng(sc.seed);
noise = sc.noise_sd * randn(Ns, 1);

% speed-rate logs
t     = (0:Ns-1)' * C.Ts_speed;
w_ref = sc.ref(t);
w_ref = w_ref(:);
[w_true, w_meas, e, z_used, iq_raw, iq_app, Kp_log, Ki_log, G, TL_log] = deal(zeros(Ns, 1));
[clip, hcode, upd] = deal(zeros(Ns, 1));

% plant-rate logs
tf = (0:Nf-1)' * C.Ts;
[id_f, iq_f, w_f, th_f, vd_f, vq_f, iqref_f] = deal(zeros(Nf, 1));
vsat_f = false(Nf, 1);

x = [0; 0; sc.ref(0); 0];          % start at the initial reference speed
stc.zd = 0;  stc.zq = 0;           % current PI integrators
sts.z = 0;                         % speed PI integrator
Kp = C.Kp_s;
Ki = C.Ki_s;
upd(1) = -1;

for k = 1:Ns
    w_true(k) = x(3);
    w_meas(k) = x(3) + noise(k);
    e(k) = w_ref(k) - w_meas(k);

    % gain update from the previous sample
    % ctrl.G_const (optional): constant sensitivity used in the update
    % instead of the ELM value; the hold rule still uses the ELM G
    if adaptive && k > 1
        Gu = G(k-1);
        if isfield(ctrl, 'G_const') && ~isempty(ctrl.G_const)
            Gu = ctrl.G_const;
        end
        [Kp, Ki, upd(k)] = adaptive_gains(Kp, Ki, e(k-1), z_used(k-1), ...
            Gu, e(k), hcode(k-1), ctrl.A);
    end
    Kp_log(k) = Kp;
    Ki_log(k) = Ki;

    % speed PI and command limit
    [iq_pi, sts, pinfo] = speed_pi(e(k), Kp, Ki, sts, C.Ts_speed, C.iq_lim);
    z_used(k) = pinfo.z_used;
    iq_raw(k) = pinfo.raw + d(k);
    iq_app(k) = min(max(iq_pi + d(k), -C.iq_lim), C.iq_lim);
    clip(k)   = pinfo.clip || (iq_app(k) ~= iq_pi + d(k));

    % ELM sensitivity at the applied command
    if adaptive
        if k > 1
            xr = [w_meas(k), w_meas(k-1), iq_app(k), iq_app(k-1)];
        else
            xr = [w_meas(k), w_meas(k), iq_app(k), iq_app(k)];
        end
        G(k) = elm_jacobian(ctrl.M, xr);
        span = ctrl.M.x_range(2,:) - ctrl.M.x_range(1,:);
        out_rng = any(xr < ctrl.M.x_range(1,:) - ctrl.A.range_margin*span | ...
                      xr > ctrl.M.x_range(2,:) + ctrl.A.range_margin*span);
        if clip(k)
            hcode(k) = 1;
        elseif ~isfinite(G(k)) || G(k) < ctrl.A.G_min || G(k) > ctrl.A.G_max
            hcode(k) = 3;
        elseif out_rng
            hcode(k) = 4;
        end
    end

    % inner loop over one speed sample
    TL = sc.TL(t(k));
    TL_log(k) = TL;
    for n = 1:C.N_speed
        j = (k-1)*C.N_speed + n;
        TLj = sc.TL(tf(j));
        [v, stc, vs] = current_pi(C.id_ref, iq_app(k), x(1), x(2), x(3), stc, C, P);
        id_f(j) = x(1);  iq_f(j) = x(2);  w_f(j) = x(3);  th_f(j) = x(4);
        vd_f(j) = v(1);  vq_f(j) = v(2);  vsat_f(j) = vs;
        iqref_f(j) = iq_app(k);
        x = rk4_step(@pmsm_dq, x, v, TLj, Pp, C.Ts);
    end
    if adaptive && hcode(k) == 0 && any(vsat_f((k-1)*C.N_speed + (1:C.N_speed)))
        hcode(k) = 2;
    end
end

L.name = sc.name;
L.label = sc.label;
L.mode = ctrl.mode;
L.t = t;  L.w_ref = w_ref;  L.w_true = w_true;  L.w_meas = w_meas;
L.e = e;  L.z_used = z_used;  L.iq_raw = iq_raw;  L.iq_ref = iq_app;
L.clip = clip;  L.Kp = Kp_log;  L.Ki = Ki_log;  L.G = G;
L.hold = hcode;  L.upd = upd;  L.TL = TL_log;  L.d = d;
L.tf = tf;  L.id = id_f;  L.iq = iq_f;  L.w = w_f;  L.theta = th_f;
L.vd = vd_f;  L.vq = vq_f;  L.vsat = vsat_f;  L.iqref_f = iqref_f;
L.Jfac = sc.Jfac;  L.noise_sd = sc.noise_sd;
L.steps = sc.steps;  L.loads = sc.loads;
L.Ts = C.Ts;  L.Ts_speed = C.Ts_speed;  L.iq_lim = C.iq_lim;  L.Vmax = P.Vmax;
L.iq_rated = P.iq_rated;

end
