% make_figures
% Rebuilds every PNG figure from the saved MAT files without running the
% simulations again. Needs data/ident_data.mat, results/baseline.mat,
% results/elm_model.mat and results/scenario_results.mat.
% The animation is rebuilt with main_step5_animate.

clear; close all;
D = project_paths();

load(fullfile(D.results, 'baseline.mat'), 'L');
plot_results('foc_diagram', [], D.fig);
plot_results('baseline', L, D.fig);

load(fullfile(D.data, 'ident_data.mat'), 'runs');
plot_results('ident_data', runs, D.fig);

load(fullfile(D.results, 'elm_model.mat'), 'SEL', 'pred', 'jc', 'pc');
plot_results('elm_selection', SEL, D.fig);
plot_results('pred_test', pred, D.fig);
plot_results('jacobian_check', struct('jc', jc, 'pc', pc), D.fig);

load(fullfile(D.results, 'scenario_results.mat'), 'F', 'Aa', 'MT');
for i = 1:numel(F)
    plot_results('scenario', struct('F', F(i), 'A', Aa(i)), D.fig);
end
plot_results('load_zoom', struct('F', F(2), 'A', Aa(2)), D.fig);
plot_results('summary', MT, D.fig);
