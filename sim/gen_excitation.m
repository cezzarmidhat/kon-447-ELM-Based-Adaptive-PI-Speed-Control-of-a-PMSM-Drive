function E = gen_excitation(T, Ts_speed, seed, opt)
% Random speed reference and bounded q-current excitation for one
% identification run.
%   Reference : trapezoid; levels in opt.rpm_range, plateau length in
%               opt.plateau, ramp rate in opt.rate [rpm/s]
%   Excitation: random-level steps in [-opt.amp, opt.amp] A, each level
%               held for a random time in opt.hold [s]; added to the
%               speed PI output before the current command limit.

rng(seed);
N = round(T / Ts_speed);

% speed reference breakpoints [s, rpm]
t_bp = 0;
r_bp = 0;
t = 0.05;
r = 0;
while t < T
    r_new = opt.rpm_range(1) + rand*diff(opt.rpm_range);
    rate  = opt.rate(1) + rand*diff(opt.rate);
    t_ramp = abs(r_new - r) / rate;
    t_bp = [t_bp, t, t + t_ramp];          %#ok<AGROW>
    r_bp = [r_bp, r, r_new];               %#ok<AGROW>
    t = t + t_ramp + opt.plateau(1) + rand*diff(opt.plateau);
    r = r_new;
end
t_bp = [t_bp, max(T, t) + 1];
r_bp = [r_bp, r];

% excitation steps
d = zeros(N, 1);
k = 1;
while k <= N
    len = round((opt.hold(1) + rand*diff(opt.hold)) / Ts_speed);
    d(k:min(N, k+len-1)) = opt.amp * (2*rand - 1);
    k = k + len;
end

E.t_bp = t_bp;
E.rpm_bp = r_bp;
E.d = d;
E.seed = seed;
E.opt = opt;

end
