function G = elm_jacobian(M, x)
% Analytic derivative of the predicted speed with respect to the current
% command slot, in physical units [(rad/s)/A].
%   a = W*xn + b,  h = tanh(a),  yn = beta'*h
%   G = (sd_y / sd_u) * beta' * ((1 - h.^2) .* W(:, iu))
% x  : one raw regressor row [w(k) w(k-1) iq_ref(k) iq_ref(k-1)]
% iu : slot of iq_ref(k) (M.iu = 3)
% The target is dw = w(k+1) - w(k) and w(k) does not depend on iq_ref(k),
% so d w(k+1)/d iq_ref(k) = d dw/d iq_ref(k).

xn = (x(:) - M.Sx.mu(:)) ./ M.Sx.sd(:);
h  = tanh(M.W * xn + M.b);
G  = (M.Sy.sd / M.Sx.sd(M.iu)) * (M.beta' * ((1 - h.^2) .* M.W(:, M.iu)));

end
