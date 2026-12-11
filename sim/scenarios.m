function S = scenarios(set_name)
% Closed-loop scenarios. 'tune' is used to choose the adaptation rates,
% 'test' is the final comparison (run once with frozen settings).
% Fields:
%   ref(t)   speed reference [rad/s]     TL(t)  load torque [N m]
%   Jfac     plant inertia / nominal (whole run, from t = 0)
%   noise_sd std of white Gaussian noise on the measured speed [rad/s]
%   steps    rows [t_ramp_start, t_ramp_end, t_window_end] for overshoot
%   loads    load change times [s] for recovery metrics

rpm = 2*pi/60;
trap = @(tb, rb) @(t) rpm * interp1(tb, rb, min(t, tb(end)), 'linear');
step_load = @(t0, t1, T1) @(t) T1 * (t >= t0 & t < t1);

base = struct('name', '', 'label', '', 'T', 3, 'ref', [], 'TL', @(t) 0*t, ...
    'Jfac', 1, 'noise_sd', 0, 'seed', 0, 'steps', zeros(0,3), 'loads', []);

switch set_name
    case 'test'
        tb = [0 0.1 0.35 1.2 1.45 2.2 2.4 3.0];
        rb = [0 0   1500 1500 3000 3000 1000 1000];
        stp = [0.1 0.35 1.2; 1.2 1.45 2.2; 2.2 2.4 3.0];
        tb2 = [0 0.1 0.4 3.0];
        rb2 = [0 0 2000 2000];

        S(1) = base;
        S(1).name = 'nominal';   S(1).label = 'S1 nominal tracking';
        S(1).ref = trap(tb, rb); S(1).steps = stp;

        S(2) = base;
        S(2).name = 'load_step'; S(2).label = 'S2 load step 6 N m at 2000 rpm';
        S(2).ref = trap(tb2, rb2);
        S(2).TL = step_load(1.0, 2.0, 6);  S(2).loads = [1.0 2.0];

        S(3) = base;
        S(3).name = 'inertia_x3'; S(3).label = 'S3 inertia 3 J_n, load 4 N m';
        S(3).ref = trap(tb, rb);  S(3).steps = stp;
        S(3).Jfac = 3;
        S(3).TL = step_load(0.7, 99, 4);   S(3).loads = 0.7;

        S(4) = base;
        S(4).name = 'inertia_x05'; S(4).label = 'S4 inertia 0.5 J_n, load 4 N m';
        S(4).ref = trap(tb, rb);  S(4).steps = stp;
        S(4).Jfac = 0.5;
        S(4).TL = step_load(0.7, 99, 4);   S(4).loads = 0.7;

        S(5) = base;
        S(5).name = 'noise';     S(5).label = 'S5 speed noise 1 rad/s, load step';
        S(5).ref = trap(tb2, rb2);
        S(5).TL = step_load(1.0, 2.0, 6);  S(5).loads = [1.0 2.0];
        S(5).noise_sd = 1.0;  S(5).seed = 505;

        S(6) = base;
        S(6).name = 'unseen_ref'; S(6).label = 'S6 sinusoidal reference (unseen)';
        ramp = trap([0 0.1 0.5 3.0], [0 0 1800 1800]);
        S(6).ref = @(t) ramp(t) + rpm*900*sin(2*pi*1.5*(t-0.5)).*(t >= 0.5);
        S(6).TL = @(t) 2 + 0*t;

    case 'tune'
        tb = [0 0.1 0.4 1.3 1.5 2.5];
        rb = [0 0   2500 2500 800 800];
        stp = [0.1 0.4 1.3; 1.3 1.5 2.5];

        S(1) = base;
        S(1).name = 'tune_nominal'; S(1).label = 'V1 tuning, nominal J';
        S(1).T = 2.5; S(1).ref = trap(tb, rb); S(1).steps = stp;
        S(1).TL = step_load(0.8, 99, 5);  S(1).loads = 0.8;

        S(2) = base;
        S(2).name = 'tune_inertia'; S(2).label = 'V2 tuning, 2 J_n';
        S(2).T = 2.5; S(2).ref = trap(tb, rb); S(2).steps = stp;
        S(2).Jfac = 2;
        S(2).TL = step_load(0.8, 99, 5);  S(2).loads = 0.8;

    otherwise
        error('unknown scenario set %s', set_name);
end

end
