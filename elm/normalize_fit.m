function S = normalize_fit(X)
% Mean and standard deviation of each column (training data only).

S.mu = mean(X, 1);
S.sd = std(X, 0, 1);
S.sd(S.sd == 0) = 1;

end
