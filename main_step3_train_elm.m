% main_step3_train_elm
% ELM training, model selection on validation data, final test check,
% and Jacobian verification.
% Inputs : data/ident_data.mat
% Outputs: results/elm_model.mat, results/metrics/elm_selection.csv,
%          results/metrics/prediction_test.csv, results/metrics/jacobian_check.csv,
%          figures fig_elm_selection, fig_pred_test, fig_jacobian_check

clear; close all;
D = project_paths();
P = params_pmsm();
C = controller_params(P);
load(fullfile(D.data, 'ident_data.mat'), 'runs');

% regressors per run (lags never cross run boundaries)
pick = @(s) runs(strcmp({runs.set}, s));
[Xtr, Ytr] = stack(pick('train'));

Sx = normalize_fit(Xtr);
Sy = normalize_fit(Ytr);
Xtr_n = normalize_apply(Xtr, Sx);
Ytr_n = normalize_apply(Ytr, Sy);

% model selection on the validation runs
nh_list  = [10 25 50 100 200 400];
lam_list = [1e-6 1e-4 1e-2 1];
seed = 7;
val = pick('val');
sel = [];
for nh = nh_list
    for lam = lam_list
        M = elm_train(Xtr_n, Ytr_n, nh, lam, seed);
        M.Sx = Sx;  M.Sy = Sy;  M.iu = 3;
        r1 = 0;  rf = 0;
        for i = 1:numel(val)
            R = eval_prediction(M, val(i).w_meas, val(i).iq_ref);
            r1 = r1 + R.rmse_one^2;
            rf = rf + R.rmse_free^2;
        end
        r1 = sqrt(r1/numel(val));
        rf = sqrt(rf/numel(val));
        rt = sqrt(mean((elm_predict(M, Xtr) - Ytr).^2));
        sel(end+1, :) = [nh, lam, rt, r1, rf]; %#ok<SAGROW>
    end
end
SEL = array2table(sel, 'VariableNames', {'nh', 'lambda', 'train_one_step_rmse', 'val_one_step_rmse', 'val_free_run_rmse'});
writetable(SEL, fullfile(D.metrics, 'elm_selection.csv'));
disp(SEL);

% selection: lowest validation free-run RMSE
[~, ib] = min(sel(:, 5));
nh = sel(ib, 1);  lam = sel(ib, 2);
M = elm_train(Xtr_n, Ytr_n, nh, lam, seed);
M.Sx = Sx;  M.Sy = Sy;  M.iu = 3;
M.inputs = {'w(k) [rad/s]', 'w(k-1) [rad/s]', 'iq_ref(k) [A]', 'iq_ref(k-1) [A]'};
M.target = 'w(k+1) - w(k) [rad/s]';
M.criterion = 'lowest validation free-run RMSE';
M.x_range = [min(Xtr); max(Xtr)];
fprintf('Selected ELM: nh = %d, lambda = %g\n', nh, lam);

% linear ARX on the same regressors (comparison only)
lin = ([Xtr, ones(size(Xtr,1),1)]' * [Xtr, ones(size(Xtr,1),1)]) \ ([Xtr, ones(size(Xtr,1),1)]' * Ytr);

% test runs: looked at only after the model is fixed
tst = [pick('test'), pick('test_load')];
pred = struct([]);
rows = {};
for i = 1:numel(tst)
    R = eval_prediction(M, tst(i).w_meas, tst(i).iq_ref, lin);
    R.t = tst(i).t;  R.name = sprintf('%s_%d', tst(i).set, tst(i).seed);
    pred = [pred, R]; %#ok<AGROW>
    rows(end+1, :) = {R.name, R.rmse_one, R.rmse_free, R.rmse_pers, R.rmse_lin_one, R.rmse_lin_free}; %#ok<SAGROW>
end
PT = cell2table(rows, 'VariableNames', {'run', 'elm_one_step', 'elm_free_run', 'persistence', 'linear_one_step', 'linear_free_run'});
writetable(PT, fullfile(D.metrics, 'prediction_test.csv'));
disp(PT);

% Jacobian check 1: analytic vs central difference on the ELM itself
trv = [pick('train'), pick('val')];
rng(11);
Xall = [];
for i = 1:numel(trv)
    Xall = [Xall; build_regressors(trv(i).w_meas, trv(i).iq_ref)]; %#ok<AGROW>
end
ip = randi(size(Xall, 1), 12, 1);
du = 0.5;                                       % [A]
jc = zeros(numel(ip), 4);
for i = 1:numel(ip)
    x = Xall(ip(i), :);
    xp = x;  xp(3) = xp(3) + du;
    xm = x;  xm(3) = xm(3) - du;
    Gn = (elm_predict(M, xp) - elm_predict(M, xm)) / (2*du);
    jc(i, :) = [x(1)*60/(2*pi), x(3), elm_jacobian(M, x), Gn];
end

% Jacobian check 2: plant response to a small change of iq_ref over one
% speed sample, from the same state (steady currents, TL = 0)
du_p = 2;                                       % [A]
pc = [];
for n0 = [500 1500 2500]
    for iq0 = [0 30 60]
        w0 = n0*2*pi/60;
        dw = zeros(1, 2);
        sgn = [1 -1];
        for s = 1:2
            x = [0; iq0; w0; 0];
            st.zd = 0;  st.zq = P.Rs*iq0/C.Ki_c;
            for n = 1:C.N_speed
                [v, st] = current_pi(0, iq0 + sgn(s)*du_p, x(1), x(2), x(3), st, C, P);
                x = rk4_step(@pmsm_dq, x, v, 0, P, C.Ts);
            end
            dw(s) = x(3);
        end
        Gp = (dw(1) - dw(2)) / (2*du_p);
        Ge = elm_jacobian(M, [w0, w0, iq0, iq0]);
        pc(end+1, :) = [n0, iq0, Ge, Gp]; %#ok<SAGROW>
    end
end
JC = array2table([[jc, zeros(size(jc,1),1)]; [pc, ones(size(pc,1),1)]], ...
    'VariableNames', {'speed_rpm', 'iq_A', 'G_elm', 'G_check', 'check_type'});
writetable(JC, fullfile(D.metrics, 'jacobian_check.csv'));
fprintf('ELM analytic vs finite difference: max rel. error %.2e\n', max(abs(jc(:,3)-jc(:,4))./abs(jc(:,4))));
fprintf('ELM vs plant: G_elm %.4f..%.4f, G_plant %.4f..%.4f (rad/s)/A, Kt/J*Ts = %.4f\n', ...
    min(pc(:,3)), max(pc(:,3)), min(pc(:,4)), max(pc(:,4)), P.Kt/P.J*C.Ts_speed);

save(fullfile(D.results, 'elm_model.mat'), 'M', 'lin', 'SEL', 'PT', 'JC', 'pred', 'jc', 'pc');

plot_results('elm_selection', SEL, D.fig);
plot_results('pred_test', pred, D.fig);
plot_results('jacobian_check', struct('jc', jc, 'pc', pc), D.fig);

function [X, Y] = stack(r)
X = [];  Y = [];
for i = 1:numel(r)
    [Xi, Yi] = build_regressors(r(i).w_meas, r(i).iq_ref);
    X = [X; Xi];  %#ok<AGROW>
    Y = [Y; Yi];  %#ok<AGROW>
end
end
