function [A, B, Ad, Bd] = servo_model(p)
%SERVO_MODEL State-space model of the servo, derived from first principles.
%   States  x = [i; w; theta]   current [A], motor speed [rad/s],
%                               surface angle [rad]
%   Inputs  u = [V; T_load]     voltage [V], load torque at the surface [N*m]
%
%   Electrical:  L di/dt     = V - R i - Ke w
%   Mechanical:  J dw/dt     = Kt i - b w - T_load / N
%   Gearbox:     dtheta/dt   = w / N

A = [-p.R/p.L,  -p.Ke/p.L,  0
      p.Kt/p.J, -p.b/p.J,   0
      0,         1/p.N,     0];

B = [1/p.L,  0
     0,     -1/(p.N*p.J)
     0,      0];

% Exact discretization for inputs that are constant during one period (ZOH).
M  = expm([A, B; zeros(2, 5)] * p.Ts);
Ad = M(1:3, 1:3);
Bd = M(1:3, 4:5);
end
