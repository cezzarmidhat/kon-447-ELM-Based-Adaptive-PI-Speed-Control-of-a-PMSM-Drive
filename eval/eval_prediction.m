function R = eval_prediction(M, w, u, lin)
% One-step and free-run prediction on one run.
% w : measured speed [rad/s], u : applied iq_ref [A] (same record for both)
% lin : optional linear model, coefficients for [x 1] -> dw
% One-step : x(k) uses measured w(k), w(k-1)
% Free-run : starts from the measured w(1), w(2); afterwards only the
%            model's own predictions fill the speed slots.
% Persistence : w_hat(k+1) = w(k)

w = w(:);  u = u(:);
N = numel(w);

[X, ~] = build_regressors(w, u);
w1 = [w(1:2); w(2:N-1) + elm_predict(M, X)];

wf = zeros(N, 1);
wf(1:2) = w(1:2);
for k = 2:N-1
    xk = [wf(k), wf(k-1), u(k), u(k-1)];
    wf(k+1) = wf(k) + elm_predict(M, xk);
end

wp = [w(1); w(1:N-1)];

idx = (3:N)';                % samples that are real predictions
rmse = @(a) sqrt(mean((a(idx) - w(idx)).^2));

R.w = w;  R.one = w1;  R.free = wf;  R.pers = wp;
R.rmse_one  = rmse(w1);
R.rmse_free = rmse(wf);
R.rmse_pers = rmse(wp);

if nargin > 3 && ~isempty(lin)
    wl1 = [w(1:2); w(2:N-1) + [X, ones(size(X,1),1)] * lin];
    wlf = zeros(N, 1);
    wlf(1:2) = w(1:2);
    for k = 2:N-1
        wlf(k+1) = wlf(k) + [wlf(k), wlf(k-1), u(k), u(k-1), 1] * lin;
    end
    R.lin_one = wl1;  R.lin_free = wlf;
    R.rmse_lin_one  = rmse(wl1);
    R.rmse_lin_free = rmse(wlf);
end

end
