function plot_results(kind, data, outdir)
% All report figures. Each kind writes PNG files (300 dpi) to outdir.
%   'foc_diagram'    data = []                 -> fig_foc_block_diagram.png
%   'baseline'       data = log of S1 fixed    -> fig_baseline_nominal.png
%   'ident_data'     data = runs               -> fig_ident_data.png
%   'elm_selection'  data = SEL table          -> fig_elm_selection.png
%   'pred_test'      data = pred struct        -> fig_pred_test.png
%   'jacobian_check' data = struct(jc, pc)     -> fig_jacobian_check.png
%   'scenario'       data = struct(F, A)       -> fig_scen_<name>.png
%   'load_zoom'      data = struct(F, A)       -> fig_load_zoom.png
%   'summary'        data = metrics struct     -> fig_metrics_summary.png
% Colors: fixed PI blue, adaptive PI orange, reference black dashed.

switch kind
    case 'foc_diagram',    foc_diagram(outdir);
    case 'baseline',       baseline(data, outdir);
    case 'ident_data',     ident_data(data, outdir);
    case 'elm_selection',  elm_selection(data, outdir);
    case 'pred_test',      pred_test(data, outdir);
    case 'jacobian_check', jacobian_check(data, outdir);
    case 'scenario',       scenario(data.F, data.A, outdir);
    case 'load_zoom',      load_zoom(data.F, data.A, outdir);
    case 'summary',        summary(data, outdir);
    otherwise, error('unknown figure kind %s', kind);
end

end

% ------------------------------------------------------------------------
function c = col(name)
switch name
    case 'fixed',    c = [0.00 0.45 0.74];
    case 'adaptive', c = [0.85 0.33 0.10];
    case 'ref',      c = [0 0 0];
    case 'grey',     c = [0.5 0.5 0.5];
end
end

function fig = newfig(w, h)
fig = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 w h], 'Color', 'w');
if isprop(fig, 'Theme')
    fig.Theme = 'light';           % R2025a+ may default to the dark theme
end
end

function save_png(fig, outdir, name)
exportgraphics(fig, fullfile(outdir, [name '.png']), 'Resolution', 300);
close(fig);
end

% ------------------------------------------------------------------------
function foc_diagram(outdir)
fig = newfig(24, 9);
ax = axes(fig, 'Position', [0 0 1 1]);
axis(ax, [0 24 0 9]);  axis(ax, 'off');  hold(ax, 'on');

blk = @(x, y, w, h, s) block(ax, x, y, w, h, s);
blk(1.6, 4.0, 2.6, 1.6, {'Speed PI', 'K_p(k), K_i(k)'});
blk(5.4, 4.0, 1.6, 1.6, {'i_q limit'});
blk(8.3, 4.0, 3.0, 1.6, {'dq current PI', '+ decoupling'});
blk(12.6, 4.0, 2.2, 1.6, {'|v| \leq V_{max}'});
blk(16.0, 4.0, 3.2, 1.6, {'PMSM dq model', 'RK4, T_s = 100 \mus'});
blk(8.3, 0.8, 3.0, 1.4, {'ELM', '\partial\omega(k+1)/\partial i_{q,ref}(k)'});
blk(1.6, 0.8, 2.8, 1.4, {'Gain update', '(gradient step)'});

arrow(ax, [0.3 1.6], [4.8 4.8]);  text(ax, 0.2, 5.3, '\omega_{ref}', 'FontSize', 10);
arrow(ax, [4.2 5.4], [4.8 4.8]);
arrow(ax, [7.0 8.3], [4.8 4.8]);  text(ax, 7.1, 5.3, 'i_{q,ref}', 'FontSize', 10);
text(ax, 7.1, 6.3, 'i_{d,ref} = 0', 'FontSize', 10);  arrow(ax, [7.8 8.3], [5.4 5.4]);
arrow(ax, [11.3 12.6], [4.8 4.8]);  text(ax, 11.4, 5.3, 'v_d, v_q', 'FontSize', 10);
arrow(ax, [14.8 16.0], [4.8 4.8]);
arrow(ax, [19.2 22.5], [4.8 4.8]);  text(ax, 20.2, 5.3, '\omega_m, \theta_m', 'FontSize', 10);

% speed feedback (encoder), current feedback
plot(ax, [21 21 2.9 2.9], [4.8 7.6 7.6 5.6], 'k-');  arrow(ax, [2.9 2.9], [6.2 5.6]);
text(ax, 9.5, 8.0, 'speed feedback \omega_{meas} (encoder, ideal or with noise)', 'FontSize', 9);
plot(ax, [17.6 17.6 9.8 9.8], [4.0 3.2 3.2 4.0], 'k-');  arrow(ax, [9.8 9.8], [3.4 4.0]);
text(ax, 12.0, 2.9, 'i_d, i_q (ideal)', 'FontSize', 9);

% ELM path
arrow(ax, [6.2 6.2 8.3], [4.0 1.5 1.5]);
arrow(ax, [8.3 4.4], [1.2 1.2]);  text(ax, 5.5, 0.85, 'G(k)', 'FontSize', 10);
arrow(ax, [2.9 2.9], [2.2 4.0]);
text(ax, 0.2, 2.9, 'e(k+1), e(k), z(k)', 'FontSize', 9);
text(ax, 12.0, 1.4, 'speed loop T_{s,speed} = 1 ms, current loop T_s = 100 \mus', 'FontSize', 9);
save_png(fig, outdir, 'fig_foc_block_diagram');
end

function block(ax, x, y, w, h, s)
rectangle(ax, 'Position', [x y w h], 'Curvature', 0.1, 'FaceColor', [0.93 0.95 1], 'EdgeColor', 'k');
text(ax, x + w/2, y + h/2, s, 'HorizontalAlignment', 'center', 'FontSize', 10);
end

function arrow(ax, xs, ys)
plot(ax, xs, ys, 'k-');
dx = xs(end) - xs(end-1);  dy = ys(end) - ys(end-1);
n = hypot(dx, dy);  dx = dx/n*0.25;  dy = dy/n*0.25;
fill(ax, xs(end) - [dx + dy*0.5, 0, dx - dy*0.5], ys(end) - [dy - dx*0.5, 0, dy + dx*0.5], 'k');
end

% ------------------------------------------------------------------------
function baseline(L, outdir)
rpm = 60/(2*pi);
fig = newfig(16, 16);
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact');
ax = nexttile(tl);
plot(ax, L.t, L.w_ref*rpm, '--', 'Color', col('ref'));  hold(ax, 'on');
plot(ax, L.t, L.w_true*rpm, 'Color', col('fixed'));
ylabel(ax, 'speed [rpm]');  legend(ax, 'reference', 'fixed PI', 'Location', 'southeast');  grid(ax, 'on');
title(ax, 'S1 nominal tracking, fixed-gain PI');
ax = nexttile(tl);
plot(ax, L.tf, L.iqref_f, 'Color', col('grey'));  hold(ax, 'on');
plot(ax, L.tf, L.iq, 'Color', col('fixed'));  plot(ax, L.tf, L.id, ':', 'Color', col('fixed'));
ylabel(ax, 'current [A]');  legend(ax, 'i_{q,ref}', 'i_q', 'i_d', 'Location', 'northeast');  grid(ax, 'on');
ax = nexttile(tl);
plot(ax, L.tf, L.vd, 'Color', [0.47 0.67 0.19]);  hold(ax, 'on');
plot(ax, L.tf, L.vq, 'Color', [0.49 0.18 0.56]);
plot(ax, L.tf, hypot(L.vd, L.vq), 'k');
yline(ax, L.Vmax, 'r--', 'V_{max}');
ylabel(ax, 'voltage [V]');  xlabel(ax, 'time [s]');  grid(ax, 'on');
legend(ax, 'v_d', 'v_q', '|v|', 'Location', 'southwest');
save_png(fig, outdir, 'fig_baseline_nominal');
end

% ------------------------------------------------------------------------
function ident_data(runs, outdir)
rpm = 60/(2*pi);
r = runs(1);
fig = newfig(16, 11);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact');
ax = nexttile(tl);
plot(ax, r.t, r.w_ref*rpm, '--', 'Color', col('ref'));  hold(ax, 'on');
plot(ax, r.t, r.w_meas*rpm, 'Color', col('fixed'));
ylabel(ax, 'speed [rpm]');  grid(ax, 'on');  legend(ax, 'reference', 'measured', 'Location', 'best');
title(ax, sprintf('Identification run (training, seed %d)', r.seed));
ax = nexttile(tl);
plot(ax, r.t, r.iq_ref, 'Color', col('fixed'));  hold(ax, 'on');
plot(ax, r.t, r.d, 'Color', col('grey'));
ylabel(ax, 'current [A]');  xlabel(ax, 'time [s]');  grid(ax, 'on');
legend(ax, 'applied i_{q,ref}', 'excitation d', 'Location', 'best');
save_png(fig, outdir, 'fig_ident_data');
end

% ------------------------------------------------------------------------
function elm_selection(SEL, outdir)
fig = newfig(16, 7);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
lams = unique(SEL.lambda);
for p = 1:2
    ax = nexttile(tl);  hold(ax, 'on');
    for i = 1:numel(lams)
        s = SEL(SEL.lambda == lams(i), :);
        if p == 1, y = s.val_one_step_rmse; else, y = s.val_free_run_rmse; end
        plot(ax, s.nh, y, '-o', 'DisplayName', sprintf('\\lambda = %g', lams(i)));
    end
    set(ax, 'XScale', 'log', 'YScale', 'log');  grid(ax, 'on');
    xlabel(ax, 'hidden neurons');  ylabel(ax, 'RMSE [rad/s]');
    if p == 1, title(ax, 'validation one-step'); else, title(ax, 'validation free-run'); end
end
legend(ax, 'Location', 'best');
save_png(fig, outdir, 'fig_elm_selection');
end

% ------------------------------------------------------------------------
function pred_test(pred, outdir)
rpm = 60/(2*pi);
n = numel(pred);
fig = newfig(16, 5.5*n);
tl = tiledlayout(fig, n, 1, 'TileSpacing', 'compact');
for i = 1:n
    R = pred(i);
    ax = nexttile(tl);
    plot(ax, R.t, R.w*rpm, 'k', 'LineWidth', 1.2);  hold(ax, 'on');
    plot(ax, R.t, R.one*rpm, '--', 'Color', col('fixed'));
    plot(ax, R.t, R.free*rpm, 'Color', col('adaptive'));
    ylabel(ax, 'speed [rpm]');  grid(ax, 'on');
    title(ax, sprintf('%s: RMSE one-step %.2g, free-run %.3g, persistence %.2f rad/s', ...
        strrep(R.name, '_', '\_'), R.rmse_one, R.rmse_free, R.rmse_pers), 'FontWeight', 'normal');
    if i == 1, legend(ax, 'measured', 'one-step', 'free-run', 'Location', 'best'); end
end
xlabel(ax, 'time [s]');
save_png(fig, outdir, 'fig_pred_test');
end

% ------------------------------------------------------------------------
function jacobian_check(J, outdir)
fig = newfig(16, 7);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
ax = nexttile(tl);
plot(ax, J.jc(:,4), J.jc(:,3), 'o', 'Color', col('fixed'));  hold(ax, 'on');
lim = [min(J.jc(:,3:4), [], 'all') max(J.jc(:,3:4), [], 'all')];
plot(ax, lim, lim, 'k--');  grid(ax, 'on');
xlabel(ax, 'central difference [(rad/s)/A]');  ylabel(ax, 'analytic [(rad/s)/A]');
title(ax, 'ELM: analytic vs numeric', 'FontWeight', 'normal');
ax = nexttile(tl);
b = bar(ax, [J.pc(:,3), J.pc(:,4)]);
b(1).FaceColor = col('adaptive');  b(2).FaceColor = col('fixed');
lbl = arrayfun(@(a, c) sprintf('%d/%d', a, c), J.pc(:,1), J.pc(:,2), 'UniformOutput', false);
set(ax, 'XTickLabel', lbl, 'XTickLabelRotation', 60);  grid(ax, 'on');
xlabel(ax, 'operating point [rpm / A]');  ylabel(ax, 'G [(rad/s)/A]');
legend(ax, 'ELM', 'plant (\pm2 A)', 'Location', 'best');
title(ax, 'ELM vs plant sensitivity', 'FontWeight', 'normal');
save_png(fig, outdir, 'fig_jacobian_check');
end

% ------------------------------------------------------------------------
function scenario(F, A, outdir)
rpm = 60/(2*pi);
fig = newfig(16, 19);
tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact');
title(tl, A.label, 'Interpreter', 'none');
ax = nexttile(tl);
plot(ax, F.t, F.w_ref*rpm, '--', 'Color', col('ref'));  hold(ax, 'on');
plot(ax, F.t, F.w_true*rpm, 'Color', col('fixed'));
plot(ax, A.t, A.w_true*rpm, 'Color', col('adaptive'));
ylabel(ax, 'speed [rpm]');  grid(ax, 'on');
legend(ax, 'reference', 'fixed PI', 'adaptive PI', 'Location', 'best');
ax = nexttile(tl);
plot(ax, F.t, (F.w_ref - F.w_true)*rpm, 'Color', col('fixed'));  hold(ax, 'on');
plot(ax, A.t, (A.w_ref - A.w_true)*rpm, 'Color', col('adaptive'));
ylabel(ax, 'error [rpm]');  grid(ax, 'on');
yyaxis(ax, 'right');  plot(ax, F.t, F.TL, 'k:');  ylabel(ax, 'T_L [N m]');
ax.YAxis(2).Color = 'k';
ax = nexttile(tl);
plot(ax, F.tf, F.iqref_f, 'Color', col('fixed'));  hold(ax, 'on');
plot(ax, A.tf, A.iqref_f, 'Color', col('adaptive'));
plot(ax, F.tf, F.iq, ':', 'Color', 0.6*col('fixed'));
plot(ax, A.tf, A.iq, ':', 'Color', 0.6*col('adaptive'));
ylabel(ax, 'current [A]');  grid(ax, 'on');
legend(ax, 'i_{q,ref} fixed', 'i_{q,ref} adaptive', 'i_q fixed', 'i_q adaptive', 'Location', 'best', 'NumColumns', 2);
ax = nexttile(tl);
plot(ax, A.t, A.Kp / A.Kp(1), 'Color', col('adaptive'));  hold(ax, 'on');
plot(ax, A.t, A.Ki / A.Ki(1), '--', 'Color', col('adaptive'));
plot(ax, F.t, F.Kp / F.Kp(1), 'Color', col('fixed'));
ylabel(ax, 'gain / nominal');  xlabel(ax, 'time [s]');  grid(ax, 'on');
legend(ax, 'K_p adaptive', 'K_i adaptive', 'fixed', 'Location', 'best');
save_png(fig, outdir, ['fig_scen_' A.name]);
end

% ------------------------------------------------------------------------
function load_zoom(F, A, outdir)
rpm = 60/(2*pi);
t0 = F.loads(1);
w = F.t >= t0 - 0.05 & F.t <= t0 + 0.4;
wf = F.tf >= t0 - 0.05 & F.tf <= t0 + 0.4;
fig = newfig(16, 10);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact');
title(tl, sprintf('%s: zoom on the load change at %.1f s', A.label, t0), 'Interpreter', 'none');
ax = nexttile(tl);
plot(ax, F.t(w), F.w_ref(w)*rpm, '--', 'Color', col('ref'));  hold(ax, 'on');
plot(ax, F.t(w), F.w_true(w)*rpm, 'Color', col('fixed'));
plot(ax, A.t(w), A.w_true(w)*rpm, 'Color', col('adaptive'));
ylabel(ax, 'speed [rpm]');  grid(ax, 'on');
legend(ax, 'reference', 'fixed PI', 'adaptive PI', 'Location', 'best');
ax = nexttile(tl);
plot(ax, F.tf(wf), F.iq(wf), 'Color', col('fixed'));  hold(ax, 'on');
plot(ax, A.tf(wf), A.iq(wf), 'Color', col('adaptive'));
ylabel(ax, 'i_q [A]');  xlabel(ax, 'time [s]');  grid(ax, 'on');
save_png(fig, outdir, 'fig_load_zoom');
end

% ------------------------------------------------------------------------
function summary(MT, outdir)
fig = newfig(16, 7);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
short = cellfun(@strtok, MT.label, 'UniformOutput', false);   % S1 ... S6
names = categorical(short);
names = reordercats(names, short);
ax = nexttile(tl);
b = bar(ax, names, [MT.iae_fixed, MT.iae_adaptive]);
b(1).FaceColor = col('fixed');  b(2).FaceColor = col('adaptive');
ylabel(ax, 'IAE [rpm s]');  grid(ax, 'on');  legend(ax, 'fixed', 'adaptive', 'Location', 'best');
ax = nexttile(tl);
b = bar(ax, names, [MT.effort_fixed, MT.effort_adaptive]/1e3);
b(1).FaceColor = col('fixed');  b(2).FaceColor = col('adaptive');
ylabel(ax, 'effort \int i_{q,ref}^2 dt [10^3 A^2 s]');  grid(ax, 'on');
save_png(fig, outdir, 'fig_metrics_summary');
end
