function x_next = rk4_step(f, x, u, TL, P, h)

% Runge-Kutta 4
k1 = f(x,           u, TL, P);
k2 = f(x + h/2*k1,  u, TL, P);
k3 = f(x + h/2*k2,  u, TL, P);
k4 = f(x + h*k3,    u, TL, P);

x_next = x + h/6 * (k1 + 2*k2 + 2*k3 + k4);

end