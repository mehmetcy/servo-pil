function u = controller_step(ref, theta, p)
%CONTROLLER_STEP PC reference of control_step() in src/control.c.
%   Uses single precision, like the board.
u = single(p.Kp) * (single(ref) - single(theta));
u = min(max(u, single(-p.Vmax)), single(p.Vmax));
end
