function out = animate_pmsm(F, A, opt)
% Physical animation of the PMSM rotor driven by the simulation logs.
% F, A : logs of the fixed and the adaptive PI for the same scenario
% opt.frame_dt  simulated time between frames [s]
% opt.fps       video frame rate
% opt.mp4, opt.gif  output files ('' to skip)
% opt.gif_window    [t0 t1] simulated time shown in the GIF
% opt.png_times     simulated times saved as PNG frames, opt.png_dir
%
% Rotor angle: theta_m from the plant state (RK4, 100 us), wrapped with
% mod(theta_m, 2*pi). 4 pole pairs -> 8 magnets (red N, blue S).
% The speed text shows the TRUE simulated speed. Every frame uses the
% same time index for angle, speeds, reference, load, iq_ref and gains.
% Playback is slowed down by 1/(frame_dt*fps); this is printed on screen.

rpm = 60/(2*pi);
slow = 1 / (opt.frame_dt * opt.fps);
t_frames = 0:opt.frame_dt:F.tf(end);

fig = figure('Visible', 'off', 'Units', 'pixels', 'Position', [0 0 1280 720], 'Color', 'w');
if isprop(fig, 'Theme'), fig.Theme = 'light'; end

% two rotor views
axR(1) = axes(fig, 'Units', 'pixels', 'Position', [60 330 360 340]);
axR(2) = axes(fig, 'Units', 'pixels', 'Position', [490 330 360 340]);
lbl = {'fixed-gain PI', 'ELM-based adaptive PI'};
logs = {F, A};
for r = 1:2
    [hrot(r), hload(r), htxt(r)] = draw_motor(axR(r), lbl{r}); %#ok<AGROW>
end

% info panel
axI = axes(fig, 'Units', 'pixels', 'Position', [900 300 360 400]);
axis(axI, [0 1 0 1]);  axis(axI, 'off');
hinfo = text(axI, 0, 0.98, '', 'VerticalAlignment', 'top', 'FontName', 'Consolas', 'FontSize', 11, 'Interpreter', 'none');

% synchronized time plot
axT = axes(fig, 'Units', 'pixels', 'Position', [80 60 1150 200]);
hp(1) = plot(axT, F.t, F.w_ref*rpm, 'k--');  hold(axT, 'on');
hp(2) = plot(axT, F.t, F.w_true*rpm, 'Color', [0 0.45 0.74]);
hp(3) = plot(axT, A.t, A.w_true*rpm, 'Color', [0.85 0.33 0.10]);
yyaxis(axT, 'right');
hp(4) = plot(axT, F.t, F.TL, ':', 'Color', [0.3 0.3 0.3]);
ylabel(axT, 'T_L [N m]');  ylim(axT, [0 max(1, 1.5*max(F.TL))]);
axT.YAxis(2).Color = [0.3 0.3 0.3];
yyaxis(axT, 'left');
hcur = xline(axT, 0, 'Color', [0.2 0.6 0.2], 'LineWidth', 1.5);
ylabel(axT, 'speed [rpm]');  xlabel(axT, 'simulated time [s]');  grid(axT, 'on');
legend(axT, hp, 'reference', 'fixed PI (true speed)', 'adaptive PI (true speed)', 'T_L', 'Location', 'northwest');
annotation(fig, 'textbox', [0.01 0.955 0.98 0.04], 'String', ...
    sprintf('%s   |   playback %.0fx slower than real time, frame every %.1f ms of simulated time', ...
    A.label, slow, opt.frame_dt*1e3), 'EdgeColor', 'none', 'FontSize', 11, 'Interpreter', 'none');

if ~isempty(opt.mp4)
    vw = VideoWriter(opt.mp4, 'MPEG-4');
    vw.FrameRate = opt.fps;
    vw.Quality = 90;
    open(vw);
end
gif_first = true;
png_left = opt.png_times(:)';
out.png = {};

for i = 1:numel(t_frames)
    tt = t_frames(i);
    j = min(numel(F.tf), round(tt / F.Ts) + 1);          % plant index
    k = min(numel(F.t), floor(tt / F.Ts_speed) + 1);     % speed index
    for r = 1:2
        L = logs{r};
        th = mod(L.theta(j), 2*pi);
        hrot(r).Matrix = makehgtform('zrotate', th);
        set_load_arrow(hload(r), L.TL(k));
        htxt(r).String = sprintf('n = %6.0f rpm   (ref %5.0f)', L.w(j)*rpm, L.w_ref(k)*rpm);
    end
    hcur.Value = tt;
    hinfo.String = sprintf(['t = %6.3f s (simulated)\n\n', ...
        'reference : %6.0f rpm\nload TL   : %6.2f N m\ninertia   : %4.1f x J_nom\n\n', ...
        'FIXED PI\n speed    : %6.0f rpm\n iq_ref   : %6.1f A\n Kp, Ki   : %5.2f, %6.1f\n\n', ...
        'ADAPTIVE PI\n speed    : %6.0f rpm\n iq_ref   : %6.1f A\n Kp, Ki   : %5.2f, %6.1f'], ...
        tt, F.w_ref(k)*rpm, F.TL(k), F.Jfac, ...
        F.w(j)*rpm, F.iq_ref(k), F.Kp(k), F.Ki(k), ...
        A.w(j)*rpm, A.iq_ref(k), A.Kp(k), A.Ki(k));
    drawnow;
    fr = getframe(fig);

    if ~isempty(opt.mp4)
        writeVideo(vw, fr);
    end
    if ~isempty(opt.gif) && tt >= opt.gif_window(1) && tt <= opt.gif_window(2)
        im = fr.cdata(1:2:end, 1:2:end, :);
        [ind, cmap] = rgb2ind(im, 128, 'nodither');
        if gif_first
            imwrite(ind, cmap, opt.gif, 'gif', 'LoopCount', Inf, 'DelayTime', 1/opt.fps);
            gif_first = false;
        else
            imwrite(ind, cmap, opt.gif, 'gif', 'WriteMode', 'append', 'DelayTime', 1/opt.fps);
        end
    end
    if ~isempty(png_left) && tt >= png_left(1) - 1e-9
        f = fullfile(opt.png_dir, sprintf('frame_t%04dms.png', round(tt*1e3)));
        imwrite(fr.cdata, f);
        out.png{end+1} = f;
        png_left(1) = [];
    end
end

if ~isempty(opt.mp4)
    close(vw);
end
close(fig);
out.n_frames = numel(t_frames);
out.slowdown = slow;

end

% ------------------------------------------------------------------------
function [hrot, hload, htxt] = draw_motor(ax, name)
axis(ax, [-1.25 1.25 -1.25 1.25]);  axis(ax, 'equal');  axis(ax, 'off');  hold(ax, 'on');
title(ax, name, 'FontSize', 12);
a = linspace(0, 2*pi, 200);

% stator yoke and 12 teeth
fill(ax, [1.10*cos(a), 0.90*cos(fliplr(a))], [1.10*sin(a), 0.90*sin(fliplr(a))], [0.75 0.75 0.78], 'EdgeColor', 'none');
for s = 0:11
    c = s*pi/6;  w = 0.16;
    fill(ax, [0.90*cos(c-w), 0.66*cos(c-w*0.8), 0.66*cos(c+w*0.8), 0.90*cos(c+w)], ...
             [0.90*sin(c-w), 0.66*sin(c-w*0.8), 0.66*sin(c+w*0.8), 0.90*sin(c+w)], [0.75 0.75 0.78], 'EdgeColor', [0.5 0.5 0.5]);
end

% rotor (rotates with theta_m)
hrot = hgtransform('Parent', ax);
fill(hrot, 0.60*cos(a), 0.60*sin(a), [0.55 0.55 0.58], 'EdgeColor', 'k');
for m = 0:7
    a0 = m*pi/4 + 0.06;  a1 = (m+1)*pi/4 - 0.06;
    am = linspace(a0, a1, 20);
    if mod(m, 2) == 0, cm = [0.85 0.2 0.2]; else, cm = [0.2 0.35 0.85]; end
    fill(hrot, [0.60*cos(am), 0.48*cos(fliplr(am))], [0.60*sin(am), 0.48*sin(fliplr(am))], cm, 'EdgeColor', 'none');
end
fill(hrot, 0.12*cos(a), 0.12*sin(a), [0.3 0.3 0.3]);
plot(hrot, [0 0.45], [0 0], 'k-', 'LineWidth', 4);             % shaft key
plot(hrot, 0.45, 0, 'o', 'MarkerFaceColor', [1 0.85 0], 'MarkerEdgeColor', 'k', 'MarkerSize', 9);

% load torque arc (acts against positive rotation)
hload.arc = plot(ax, NaN, NaN, '-', 'Color', [0.1 0.55 0.1], 'LineWidth', 3);
hload.head = fill(ax, NaN, NaN, [0.1 0.55 0.1], 'EdgeColor', 'none');
hload.txt = text(ax, 0, -1.22, '', 'HorizontalAlignment', 'center', 'Color', [0.1 0.55 0.1], 'FontSize', 10);
htxt = text(ax, 0, -1.42, '','HorizontalAlignment', 'center', 'FontSize', 11, 'FontName', 'Consolas');
end

function set_load_arrow(h, TL)
if TL <= 0
    set(h.arc, 'XData', NaN, 'YData', NaN);
    set(h.head, 'XData', NaN, 'YData', NaN);
    h.txt.String = 'T_L = 0 N m';
    return
end
span = min(pi, 0.4 + TL/8*pi);            % arc length grows with TL
a = linspace(-pi/2 + span/2, -pi/2 - span/2, 40);   % clockwise
r = 0.30;
set(h.arc, 'XData', r*cos(a), 'YData', r*sin(a));
ae = a(end);  t = [sin(ae), -cos(ae)];    % clockwise tangent
p = r*[cos(ae), sin(ae)];  n = [cos(ae), sin(ae)];
set(h.head, 'XData', p(1) + [0.10*t(1), -0.05*n(1), 0.05*n(1)], ...
            'YData', p(2) + [0.10*t(2), -0.05*n(2), 0.05*n(2)]);
h.txt.String = sprintf('T_L = %.1f N m', TL);
end
