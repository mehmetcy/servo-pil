function [u, state] = controller_step(ref, theta, state, p)
%CONTROLLER_STEP PC reference of control_step() in src/control.c.
%   Single precision and the same order of operations as the board.
%   Pass [] as the state of the first step.

ref = single(ref);  theta = single(theta);
Ts = single(p.Ts);  Tf = single(p.Tf);  Vmax = single(p.Vmax);
Kp = single(p.Kp);  Ki = single(p.Ki);  Kd = single(p.Kd);
if isempty(state)
    state = struct('integral', single(0), 'derivative', single(0), 'previous', theta);
end

% Derivative of the angle, not of the error: no kick when ref steps.
d_pole = Tf / (Tf + Ts);
d_gain = (1 - d_pole) * Kd / Ts;
state.derivative = d_pole*state.derivative - d_gain*(theta - state.previous);
state.previous = theta;

% Anti-windup: do not integrate when that pushes further into the limit.
e = ref - theta;
integral = state.integral + Ki*e*Ts;
u = Kp*e + integral + state.derivative;
if p.anti_windup && ((u > Vmax && e > 0) || (u < -Vmax && e < 0))
    u = Kp*e + state.integral + state.derivative;
else
    state.integral = integral;
end
u = min(max(u, -Vmax), Vmax);
end
