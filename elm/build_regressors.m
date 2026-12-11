function [X, Y] = build_regressors(w, u)
% Causal regressors for one run, sampled at the speed loop rate.
%   x(k) = [w(k), w(k-1), u(k), u(k-1)]
%   y(k) = w(k+1) - w(k)
% w : measured mechanical speed [rad/s]
% u : applied q-axis current reference iq_ref [A]
% Call this once per run; never join two runs before building lags.

w = w(:);
u = u(:);
N = numel(w);
k = (2:N-1)';

X = [w(k), w(k-1), u(k), u(k-1)];
Y = w(k+1) - w(k);

end
