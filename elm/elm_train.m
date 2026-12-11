function M = elm_train(Xn, Yn, nh, lambda, seed)
% Single hidden layer ELM with tanh activation.
% Xn : normalized inputs  (N x nx)
% Yn : normalized target  (N x 1)
% Input weights W (nh x nx) and biases b (nh x 1) are drawn from U(-1,1)
% with a fixed seed and are not trained. Output weights beta (nh x 1)
% come from ridge least squares:
%   (H'H + lambda I) beta = H' Yn   (solved with backslash, no inverse)

rng(seed);
nx = size(Xn, 2);

M.W = 2*rand(nh, nx) - 1;
M.b = 2*rand(nh, 1) - 1;

H = tanh(Xn * M.W' + M.b');
M.beta = (H'*H + lambda*eye(nh)) \ (H'*Yn);

M.nh = nh;
M.lambda = lambda;
M.seed = seed;

end
