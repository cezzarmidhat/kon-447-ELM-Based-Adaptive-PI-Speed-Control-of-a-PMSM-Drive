function R = test_compute_metrics(fun)
% Three synthetic cases for the settling and load recovery windows of
% compute_metrics (run from the project root after project_paths).
%   V1 settles     : error decays below the band and stays there
%   V2 never       : constant error outside the band
%   V3 leaves band : settles, but the last sample of the window is outside
% Reference: ramp 0 -> 1000 rpm in 0-0.1 s, step window 0.1-0.6 s
% (band 2 % of 1000 rpm = 20 rpm), load window 0.6 s to the end of the run
% (band 20 rpm). Error after each window start: 100*exp(-t/0.03) rpm,
% which enters the band after 0.03*log(5) = 0.048 s.
% fun : metrics function to test (default @compute_metrics)

if nargin < 1, fun = @compute_metrics; end
rpm = 2*pi/60;
Ts = 1e-3;
t = (0:999)' * Ts;
ref = min(t/0.1, 1) * 1000;                        % [rpm]

ws = t >= 0.1 & t < 0.6;                           % step window (as in compute_metrics)
wl = find(t >= 0.6 & t < t(end));                  % load window (ends at the last sample time)
ws = find(ws);

cases = {'V1 settles', 'V2 never settles', 'V3 leaves band at last sample'};
R = table();
for c = 1:3
    e = zeros(size(t));
    switch c
        case 1
            e(ws) = 100*exp(-(t(ws) - 0.1)/0.03);
            e(wl) = 100*exp(-(t(wl) - 0.6)/0.03);
        case 2
            e(ws) = 100;
            e(wl) = 100;
        case 3
            e(ws) = 100*exp(-(t(ws) - 0.1)/0.03);
            e(wl) = 100*exp(-(t(wl) - 0.6)/0.03);
            e(ws(end)) = 50;
            e(wl(end)) = 50;
    end
    L = struct('t', t, 'w_ref', ref*rpm, 'w_true', (ref - e)*rpm, ...
        'steps', [0 0.1 0.6], 'loads', 0.6, 'Ts_speed', Ts, 'Ts', Ts, ...
        'iq_ref', zeros(size(t)), 'clip', zeros(size(t)), 'iq', zeros(size(t)), ...
        'iq_lim', 1, 'iq_rated', 1, 'vsat', false(size(t)));
    m = fun(L);
    row = table(cases(c), m.settle, m.recovery, 'VariableNames', {'case', 'settle_s', 'recovery_s'});
    if isfield(m, 'n_settled')
        row.settled = sprintf('%d/%d', m.n_settled, m.n_win);
        row.recovered = sprintf('%d/%d', m.n_recovered, m.n_load);
    end
    R = [R; row]; %#ok<AGROW>
end

end
