% main_step2_data
% Identification data from closed-loop runs with the fixed PI.
% A bounded random-level excitation is added to the speed PI output and
% the applied (limited) iq_ref is recorded together with the measured speed.
% Separate trajectories (different seeds) are used for training,
% validation and test. Load torque is zero in these runs; the test_load
% run adds an unmeasured load step to show its effect on free-run.
% Output: data/ident_data.mat

clear; close all;
D = project_paths();
P = params_pmsm();
C = controller_params(P);

opt.rpm_range = [200 3200];      % reference levels [rpm]
opt.plateau   = [0.3 0.8];       % plateau length [s]
opt.rate      = [2000 8000];     % ramp rate [rpm/s]
opt.amp       = 25;              % excitation amplitude [A]
opt.hold      = [0.005 0.04];    % excitation level hold time [s]

sets  = {'train', 'train', 'train', 'train', 'val', 'val', 'test', 'test', 'test_load'};
seeds = [101 102 103 104 201 202 301 302 303];
T     = [8 8 8 8 6 6 6 6 6];

runs = struct([]);
for i = 1:numel(seeds)
    E = gen_excitation(T(i), C.Ts_speed, seeds(i), opt);
    sc = struct('name', sprintf('%s_%d', sets{i}, seeds(i)), 'label', '', ...
        'T', T(i), 'ref', @(t) (2*pi/60) * interp1(E.t_bp, E.rpm_bp, t, 'linear'), ...
        'TL', @(t) 0*t, 'Jfac', 1, 'noise_sd', 0, 'seed', 0, ...
        'steps', zeros(0, 3), 'loads', []);
    if strcmp(sets{i}, 'test_load')
        sc.TL = @(t) 3 * (t >= 2 & t < 4);
    end
    L = simulate_closed_loop(sc, P, C, struct('mode', 'fixed', 'd', E.d));

    runs(i).set = sets{i};
    runs(i).seed = seeds(i);
    runs(i).t = L.t;
    runs(i).w_meas = L.w_meas;
    runs(i).iq_ref = L.iq_ref;
    runs(i).w_ref = L.w_ref;
    runs(i).d = E.d;
    runs(i).TL = L.TL;
    runs(i).clip_frac = mean(L.clip);
    runs(i).vsat_frac = mean(L.vsat);
    fprintf('%-10s seed %d: %5.1f s, speed %4.0f..%4.0f rpm, iq_ref %6.1f..%5.1f A, clip %.3f, vsat %.4f\n', ...
        sets{i}, seeds(i), T(i), min(L.w_meas)*60/(2*pi), max(L.w_meas)*60/(2*pi), ...
        min(L.iq_ref), max(L.iq_ref), runs(i).clip_frac, runs(i).vsat_frac);
end

info.opt = opt;
info.Ts_speed = C.Ts_speed;
info.note = 'speed PI fixed gains, excitation added before the iq limit, TL = 0 except test_load (3 N m, 2-4 s)';
save(fullfile(D.data, 'ident_data.mat'), 'runs', 'info');

plot_results('ident_data', runs, D.fig);
