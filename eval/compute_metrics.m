function m = compute_metrics(L)
% Closed-loop metrics, all computed from the true (simulated) speed.
% Window: whole run. Units: rpm for speed errors, A for currents.
%   rmse, iae        tracking error            [rpm], [rpm s]
%   overshoot        max over the step windows, % of the step size
%   settle           mean 2 % settling time after the ramps end [s],
%                    over the windows that end inside the band
%   n_win, n_settled number of step windows / of those that end inside
%                    the 2 % band (a window that ends outside it counts
%                    as not settled and gives no settling time)
%   dip, recovery    largest speed deviation after a load change [rpm]
%                    and time until |e| < 20 rpm for good [s] (max over
%                    the windows that end inside the band);
%                    window ends at the next load change or ramp
%   n_load, n_recovered  number of load windows / of those that end
%                    with |e| <= 20 rpm
%   effort           integral of applied iq_ref^2       [A^2 s]
%   clip_time        time the speed PI command is clipped [s]
%   iq_over_time     time |iq| > iq_lim at the plant rate [s]
%   iq_over_max      largest |iq| - iq_lim                [A]
%   iq_rated_time    time |iq| > rated current            [s]
%   vsat_time        time the voltage vector is limited   [s]

rpm = 60/(2*pi);
Ts = L.Ts_speed;
err = (L.w_ref - L.w_true) * rpm;

m.rmse = sqrt(mean(err.^2));
m.iae  = sum(abs(err)) * Ts;

% step windows: overshoot and settling
os = NaN;  st = NaN;
m.n_win = 0;  m.n_settled = 0;
if ~isempty(L.steps)
    os = 0;  st_all = [];
    for i = 1:size(L.steps, 1)
        t0 = L.steps(i,1);  t1 = L.steps(i,2);  t2 = L.steps(i,3);
        r0 = interp1(L.t, L.w_ref, t0) * rpm;
        r1 = interp1(L.t, L.w_ref, t1) * rpm;
        win = L.t >= t1 & L.t < t2;
        y = L.w_true(win) * rpm;
        s = sign(r1 - r0);
        os = max(os, 100 * max(0, max(s*(y - r1))) / abs(r1 - r0));
        out = find(abs(y - r1) > 0.02*abs(r1 - r0), 1, 'last');
        if isempty(out), out = 0; end
        if out == numel(y)
            st_all(end+1) = NaN;                        %#ok<AGROW>  % ends outside the band
        else
            st_all(end+1) = out * Ts;                   %#ok<AGROW>
        end
    end
    m.n_win = numel(st_all);
    m.n_settled = sum(~isnan(st_all));
    if m.n_settled > 0
        st = mean(st_all, 'omitnan');
    end
end
m.overshoot = os;
m.settle = st;

% load changes
m.dip = NaN;  m.recovery = NaN;
m.n_load = 0;  m.n_recovered = 0;
if ~isempty(L.loads)
    dips = [];  recs = [];
    for i = 1:numel(L.loads)
        t0 = L.loads(i);
        % window ends at the next load change or the next reference ramp
        t_next = [L.loads(L.loads > t0), L.steps(L.steps(:,1) > t0, 1)', L.t(end)];
        t1 = min(t_next);
        win = find(L.t >= t0 & L.t < t1);
        ew = err(win);
        dips(end+1) = max(abs(ew));                      %#ok<AGROW>
        last = find(abs(ew) > 20, 1, 'last');
        if isempty(last), last = 0; end
        if last == numel(ew)
            recs(end+1) = NaN;                           %#ok<AGROW>  % ends outside the band
        else
            recs(end+1) = last * Ts;                     %#ok<AGROW>
        end
    end
    m.dip = max(dips);
    m.n_load = numel(recs);
    m.n_recovered = sum(~isnan(recs));
    if m.n_recovered > 0
        m.recovery = max(recs, [], 'omitnan');
    end
end

m.effort = sum(L.iq_ref.^2) * Ts;
m.clip_time = sum(L.clip) * Ts;
over = abs(L.iq) - L.iq_lim;
m.iq_over_time = sum(over > 0) * L.Ts;
m.iq_over_max = max(0, max(over));
m.iq_rated_time = sum(abs(L.iq) > L.iq_rated) * L.Ts;
m.vsat_time = sum(L.vsat) * L.Ts;

end
