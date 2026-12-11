function [M, Prls] = oselm_update(M, Prls, x, y)
% OS-ELM: recursive least squares update of the output weights for one
% new sample. Not used in the main experiment (the ELM is fixed there).
% x : raw regressor row, y : measured target dw [rad/s]
% Prls : (nh x nh) RLS matrix, start with inv(H0'H0 + lambda I) computed
%        as (H0'H0 + lambda I) \ eye(nh)

xn = (x(:)' - M.Sx.mu) ./ M.Sx.sd;
h  = tanh(M.W * xn' + M.b);          % nh x 1
yn = (y - M.Sy.mu) / M.Sy.sd;

Ph = Prls * h;
g  = Ph / (1 + h' * Ph);
M.beta = M.beta + g * (yn - h' * M.beta);
Prls = Prls - g * Ph';

end
