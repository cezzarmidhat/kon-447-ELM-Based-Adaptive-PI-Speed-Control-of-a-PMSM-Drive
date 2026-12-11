% main_step5_animate
% Physical rotor animation of scenario S3 (3x inertia, 4 N m load step),
% fixed PI and adaptive PI side by side.
% Inputs : results/scenario_results.mat
% Outputs: results/animation/pmsm_S3_fixed_vs_adaptive.mp4
%          results/animation/pmsm_S3_fixed_vs_adaptive.gif (0.6-1.6 s)
%          results/animation/frame_t*.png (representative frames)

clear; close all;
D = project_paths();
load(fullfile(D.results, 'scenario_results.mat'), 'F', 'Aa');

i = find(strcmp({F.name}, 'inertia_x3'));
opt.frame_dt = 2.5e-3;      % 45 deg per frame at 3000 rpm, no wagon-wheel effect
opt.fps = 25;
opt.mp4 = fullfile(D.anim, 'pmsm_S3_fixed_vs_adaptive.mp4');
opt.gif = fullfile(D.anim, 'pmsm_S3_fixed_vs_adaptive.gif');
opt.gif_window = [0.6 1.6];
opt.png_times = [0.30 0.75 1.35 2.40];
opt.png_dir = D.anim;
if exist(opt.gif, 'file'), delete(opt.gif); end

out = animate_pmsm(F(i), Aa(i), opt);
fprintf('Animation: %d frames, playback %.0fx slower than real time\n', out.n_frames, out.slowdown);
fprintf('  %s\n', opt.mp4, opt.gif, out.png{:});
