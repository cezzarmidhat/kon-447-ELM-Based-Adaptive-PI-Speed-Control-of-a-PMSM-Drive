function Xn = normalize_apply(X, S)
% Apply the training-data scaling to any data set.

Xn = (X - S.mu) ./ S.sd;

end
