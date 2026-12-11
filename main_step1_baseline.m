% main_step1_baseline
% Model check and fixed-gain PI baseline.
%  - steady-state voltage check against Vmax for the operating range
%  - nominal fixed PI run (scenario S1)
% Outputs: results/baseline.mat, results/metrics/voltage_check.csv,
%          results/figures/fig_foc_block_diagram.png,
%          results/figures/fig_baseline_nominal.png

clear; close all;
D = project_paths();
P = params_pmsm();
C = controller_params(P);

fprintf('Current PI : Kp = %.4f V/A, Ki = %.3f V/(A s), bandwidth %.0f rad/s\n', C.Kp_c, C.Ki_c, C.wc_c);
fprintf('Speed PI   : Kp = %.3f A/(rad/s), Ki = %.2f A/rad, crossover %.0f rad/s\n', C.Kp_s, C.Ki_s, C.wc_s);

% steady state dq voltages (id = 0, di/dt = 0):
%   vd = -w_e*Lq*iq,  vq = Rs*iq + w_e*psi_f
n_rpm = [1000 2000 3000 3300]';
iq_A  = [0 P.iq_rated/2 P.iq_rated P.iq_max];
rows = [];
for i = 1:numel(n_rpm)
    for j = 1:numel(iq_A)
        we = P.p * n_rpm(i)*2*pi/60;
        vd = -we*P.Lq*iq_A(j);
        vq = P.Rs*iq_A(j) + we*P.psi_f;
        rows(end+1, :) = [n_rpm(i), iq_A(j), iq_A(j)*P.Kt, vd, vq, hypot(vd, vq), hypot(vd, vq) <= P.Vmax]; %#ok<SAGROW>
    end
end
VC = array2table(rows, 'VariableNames', {'speed_rpm', 'iq_A', 'Te_Nm', 'vd_V', 'vq_V', 'vmag_V', 'within_Vmax'});
writetable(VC, fullfile(D.metrics, 'voltage_check.csv'));
disp(VC);

% nominal run with the fixed PI
S = scenarios('test');
L = simulate_closed_loop(S(1), P, C, struct('mode', 'fixed'));
m = compute_metrics(L);
fprintf('S1 fixed PI: RMSE %.2f rpm, overshoot %.2f %%, max |v| %.2f V (Vmax %.2f V)\n', ...
    m.rmse, m.overshoot, max(hypot(L.vd, L.vq)), P.Vmax);

save(fullfile(D.results, 'baseline.mat'), 'L', 'm', 'P', 'C', 'VC');

plot_results('foc_diagram', [], D.fig);
plot_results('baseline', L, D.fig);
