% main_step4_scenarios
% Fixed PI vs ELM-based adaptive PI.
%  1. choose the adaptation rate on the tuning scenarios (scenarios('tune'))
%  2. check that zero adaptation rates reproduce the fixed PI exactly
%  3. run the frozen settings on the test scenarios (scenarios('test'))
% Inputs : results/elm_model.mat
% Outputs: results/scenario_results.mat, results/metrics/*.csv, *.tex,
%          figures fig_scen_<name>, fig_load_zoom, fig_metrics_summary

clear; close all;
D = project_paths();
P = params_pmsm();
C = controller_params(P);
load(fullfile(D.results, 'elm_model.mat'), 'M');

% nominal ELM sensitivity over the training speed range (iq = 0), used for
% scaling the rates and for the validity band of G
Gtr =arrayfun(@(w, u) elm_jacobian(M, [w w u u]), ...
    linspace(M.x_range(1,1), M.x_range(2,1), 15), zeros(1, 15));
G0 = median(Gtr);

% adaptation settings (rates scaled so that c = relative gain change per
% sample for e(k) = e(k+1) = e_s and z = z_s)
e_s = 10;                               % error scale [rad/s]
z_s = 0.1;                              % integral scale [rad]
A.G_min = 0.25 * G0;   A.G_max = 4 * G0;
A.range_margin = 0.1;                   % 10 % of the training span
A.Kp_min = 0.5 * C.Kp_s;  A.Kp_max = 3 * C.Kp_s;
A.Ki_min = 0.5 * C.Ki_s;  A.Ki_max = 3 * C.Ki_s;
A.dKp_max = 0.01 * C.Kp_s;  A.dKi_max = 0.01 * C.Ki_s;
set_rate = @(A, c) setfield(setfield(A, 'eta_p', c * C.Kp_s / (G0 * e_s^2)), ...
                            'eta_i', c * C.Ki_s / (G0 * e_s * z_s));

% 1. tuning on separate scenarios
c_list = [1e-4 3e-4 1e-3 3e-3 1e-2 3e-2 1e-1 3e-1 1];
ST = scenarios('tune');
tune = [];
for i = 1:numel(ST)
    LF = simulate_closed_loop(ST(i), P, C, struct('mode', 'fixed'));
    mF(i) = compute_metrics(LF); %#ok<SAGROW>
end
for c = c_list
    r = zeros(1, numel(ST));
    e = zeros(1, numel(ST));
    kmax = zeros(1, numel(ST));
    for i = 1:numel(ST)
        LA = simulate_closed_loop(ST(i), P, C, struct('mode', 'adaptive', 'M', M, 'A', set_rate(A, c)));
        mA = compute_metrics(LA);
        r(i) = mA.iae / mF(i).iae;
        e(i) = mA.effort / mF(i).effort;
        kmax(i) = max([LA.Kp / A.Kp_max; LA.Ki / A.Ki_max]);
    end
    tune(end+1, :) = [c, r, mean(r), e, max(kmax)]; %#ok<SAGROW>
end
TU = array2table(tune, 'VariableNames', {'c', 'iae_ratio_V1', 'iae_ratio_V2', 'iae_ratio_mean', ...
    'effort_ratio_V1', 'effort_ratio_V2', 'max_gain_over_upper_bound'});
writetable(TU, fullfile(D.metrics, 'adaptation_tuning.csv'));
disp(TU);
% conservative choice: lowest mean IAE ratio among the rates whose gains
% stay below 95 % of the upper bound on the tuning runs
ok = tune(:, end) < 0.95;
cand = find(ok);
[~, j] = min(tune(ok, 4));
ib = cand(j);
c_sel = tune(ib, 1);
A = set_rate(A, c_sel);
fprintf('Selected c = %g: eta_p = %.4g, eta_i = %.4g (frozen for the test)\n', c_sel, A.eta_p, A.eta_i);

% 2. zero-rate equivalence
S = scenarios('test');
A0 = A;  A0.eta_p = 0;  A0.eta_i = 0;
eq_rows = [];
for i = [1 5]
    LF = simulate_closed_loop(S(i), P, C, struct('mode', 'fixed'));
    L0 = simulate_closed_loop(S(i), P, C, struct('mode', 'adaptive', 'M', M, 'A', A0));
    eq_rows(end+1, :) = [i, max(abs(LF.w_true - L0.w_true)), max(abs(LF.iq - L0.iq)), ...
        max(abs(LF.iq_ref - L0.iq_ref))]; %#ok<SAGROW>
end
EQ = array2table(eq_rows, 'VariableNames', {'scenario', 'max_dw_rad_s', 'max_diq_A', 'max_diqref_A'});
writetable(EQ, fullfile(D.metrics, 'eta0_check.csv'));
disp(EQ);

% 3. test scenarios
clear F Aa
for i = 1:numel(S)
    F(i)  = simulate_closed_loop(S(i), P, C, struct('mode', 'fixed')); %#ok<SAGROW>
    Aa(i) = simulate_closed_loop(S(i), P, C, struct('mode', 'adaptive', 'M', M, 'A', A)); %#ok<SAGROW>
end

% supplementary: fixed PI with doubled gains (not tuned, for discussion)
C2 = C;  C2.Kp_s = 2*C.Kp_s;  C2.Ki_s = 2*C.Ki_s;
for i = 1:numel(S)
    F2(i) = simulate_closed_loop(S(i), P, C2, struct('mode', 'fixed')); %#ok<SAGROW>
end
m2 = arrayfun(@compute_metrics, F2);
SUP = table({S.name}', [m2.rmse]', [m2.iae]', [m2.overshoot]', [m2.dip]', [m2.effort]', ...
    'VariableNames', {'scenario', 'rmse', 'iae', 'overshoot', 'dip', 'effort'});
writetable(SUP, fullfile(D.metrics, 'fixed_pi_2x_gains.csv'));
disp(SUP);

% metric tables
fn = {'rmse', 'iae', 'overshoot', 'settle', 'n_win', 'n_settled', 'dip', 'recovery', ...
      'n_load', 'n_recovered', 'effort', ...
      'clip_time', 'iq_over_time', 'iq_over_max', 'iq_rated_time', 'vsat_time'};
MT = table();
MT.scenario = {S.name}';
MT.label = {S.label}';
for j = 1:numel(fn)
    for i = 1:numel(S)
        mf = compute_metrics(F(i));
        ma = compute_metrics(Aa(i));
        MT.([fn{j} '_fixed'])(i, 1)    = mf.(fn{j});
        MT.([fn{j} '_adaptive'])(i, 1) = ma.(fn{j});
    end
end
writetable(MT, fullfile(D.metrics, 'closed_loop_metrics.csv'));

% why the gains did or did not move
codes = [0 1 2 3 4 6];
HS = table();
HS.scenario = {S.name}';
for c = codes
    HS.(sprintf('code_%d', c)) = arrayfun(@(L) mean(L.upd(2:end) == c), Aa)';
end
HS.Kp_final_rel = arrayfun(@(L) L.Kp(end) / L.Kp(1), Aa)';
HS.Ki_final_rel = arrayfun(@(L) L.Ki(end) / L.Ki(1), Aa)';
HS.Kp_max_rel = arrayfun(@(L) max(L.Kp) / L.Kp(1), Aa)';
writetable(HS, fullfile(D.metrics, 'adaptation_status.csv'));
disp(HS);

write_tex_tables(MT, D.metrics);
disp(MT(:, {'scenario', 'rmse_fixed', 'rmse_adaptive', 'iae_fixed', 'iae_adaptive', ...
    'overshoot_fixed', 'overshoot_adaptive', 'dip_fixed', 'dip_adaptive', 'effort_fixed', 'effort_adaptive'}));

save(fullfile(D.results, 'scenario_results.mat'), 'F', 'Aa', 'MT', 'HS', 'EQ', 'TU', 'SUP', 'A', 'c_sel', 'G0', '-v7.3');

for i = 1:numel(S)
    plot_results('scenario', struct('F', F(i), 'A', Aa(i)), D.fig);
end
plot_results('load_zoom', struct('F', F(2), 'A', Aa(2)), D.fig);
plot_results('summary', MT, D.fig);
write_report_tables(D);

% ------------------------------------------------------------------------
function write_tex_tables(MT, outdir)
% performance table
f = fopen(fullfile(outdir, 'table_performance.tex'), 'w');
fprintf(f, '%% generated by main_step4_scenarios.m\n');
fprintf(f, '\\begin{tabular}{lrrrrrrrrrr}\n\\toprule\n');
fprintf(f, ' & \\multicolumn{2}{c}{RMSE [rpm]} & \\multicolumn{2}{c}{IAE [rpm s]} & \\multicolumn{2}{c}{Overshoot [\\%%]} & \\multicolumn{2}{c}{Load dip [rpm]} & \\multicolumn{2}{c}{Effort [$10^3$ A$^2$s]} \\\\\n');
fprintf(f, 'Scenario & fix & ada & fix & ada & fix & ada & fix & ada & fix & ada \\\\\n\\midrule\n');
for i = 1:height(MT)
    fprintf(f, '%s & %.2f & %.2f & %.2f & %.2f & %s & %s & %s & %s & %.2f & %.2f \\\\\n', ...
        strtok(MT.label{i}), MT.rmse_fixed(i), MT.rmse_adaptive(i), MT.iae_fixed(i), MT.iae_adaptive(i), ...
        num(MT.overshoot_fixed(i)), num(MT.overshoot_adaptive(i)), num(MT.dip_fixed(i)), num(MT.dip_adaptive(i)), ...
        MT.effort_fixed(i)/1e3, MT.effort_adaptive(i)/1e3);
end
fprintf(f, '\\bottomrule\n\\end{tabular}\n');
fclose(f);

% constraint table
f = fopen(fullfile(outdir, 'table_constraints.tex'), 'w');
fprintf(f, '%% generated by main_step4_scenarios.m\n');
fprintf(f, '\\begin{tabular}{lrrrrrrrr}\n\\toprule\n');
fprintf(f, ' & \\multicolumn{2}{c}{Command clipped [s]} & \\multicolumn{2}{c}{$|i_q|>i_{q,max}$ [s]} & \\multicolumn{2}{c}{$|i_q|>i_{q,rated}$ [s]} & \\multicolumn{2}{c}{Voltage limited [s]} \\\\\n');
fprintf(f, 'Scenario & fix & ada & fix & ada & fix & ada & fix & ada \\\\\n\\midrule\n');
for i = 1:height(MT)
    fprintf(f, '%s & %.3f & %.3f & %.4f & %.4f & %.4f & %.4f & %.4f & %.4f \\\\\n', strtok(MT.label{i}), ...
        MT.clip_time_fixed(i), MT.clip_time_adaptive(i), MT.iq_over_time_fixed(i), MT.iq_over_time_adaptive(i), ...
        MT.iq_rated_time_fixed(i), MT.iq_rated_time_adaptive(i), MT.vsat_time_fixed(i), MT.vsat_time_adaptive(i));
end
fprintf(f, '\\bottomrule\n\\end{tabular}\n');
fclose(f);

% recovery / settling table
f = fopen(fullfile(outdir, 'table_timing.tex'), 'w');
fprintf(f, '%% generated by main_step4_scenarios.m\n');
fprintf(f, '\\begin{tabular}{lrrrrrrrr}\n\\toprule\n');
fprintf(f, ' & \\multicolumn{4}{c}{2\\%% settling after ramp} & \\multicolumn{4}{c}{Load recovery to 20 rpm} \\\\\n');
fprintf(f, ' & \\multicolumn{2}{c}{time [s]} & \\multicolumn{2}{c}{settled / windows} & \\multicolumn{2}{c}{time [s]} & \\multicolumn{2}{c}{recovered / windows} \\\\\n');
fprintf(f, 'Scenario & fix & ada & fix & ada & fix & ada & fix & ada \\\\\n\\midrule\n');
for i = 1:height(MT)
    fprintf(f, '%s & %s & %s & %s & %s & %s & %s & %s & %s \\\\\n', strtok(MT.label{i}), ...
        num(MT.settle_fixed(i), 3), num(MT.settle_adaptive(i), 3), ...
        cnt(MT.n_settled_fixed(i), MT.n_win_fixed(i)), cnt(MT.n_settled_adaptive(i), MT.n_win_adaptive(i)), ...
        num(MT.recovery_fixed(i), 3), num(MT.recovery_adaptive(i), 3), ...
        cnt(MT.n_recovered_fixed(i), MT.n_load_fixed(i)), cnt(MT.n_recovered_adaptive(i), MT.n_load_adaptive(i)));
end
fprintf(f, '\\bottomrule\n\\end{tabular}\n');
fclose(f);
end

function s = cnt(a, b)
if b == 0, s = '--'; else, s = sprintf('%d/%d', a, b); end
end

function s = num(x, d)
if nargin < 2, d = 2; end
if isnan(x), s = '--'; else, s = sprintf(['%.' num2str(d) 'f'], x); end
end
