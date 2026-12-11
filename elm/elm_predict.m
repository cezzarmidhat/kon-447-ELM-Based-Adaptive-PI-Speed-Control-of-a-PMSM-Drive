function y = elm_predict(M, X)
% Prediction in physical units. X holds raw (not normalized) regressors.
% M.Sx, M.Sy : scaling of inputs and target from the training set.

Xn = normalize_apply(X, M.Sx);
H  = tanh(Xn * M.W' + M.b');
yn = H * M.beta;
y  = yn * M.Sy.sd + M.Sy.mu;

end
