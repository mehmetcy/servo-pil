function p = servo_params()
%SERVO_PARAMS Parameters of the DC motor servo, all in SI units.
%   Plausible values for a small 12 V geared servo. They are assumptions,
%   not taken from a datasheet or measured.

p.R  = 2.0;      % armature resistance [ohm]
p.L  = 0.5e-3;   % armature inductance [H]
p.Kt = 0.02;     % torque constant [N*m/A]
p.Ke = 0.02;     % back-EMF constant [V*s/rad]
p.b  = 2e-6;     % viscous friction at the motor [N*m*s/rad]
p.N  = 100;      % gear ratio, motor speed / surface speed

J_rotor   = 2e-6;                    % [kg*m^2]
J_surface = 2e-3;                    % [kg*m^2]
p.J = J_rotor + J_surface / p.N^2;   % total inertia seen by the motor

% Controller. Must match src/control.h; run_pil detects a mismatch.
p.Vmax = 12;     % voltage limit [V]
p.Kp   = 150;    % proportional gain [V/rad]
p.Ki   = 300;    % integral gain [V/(rad s)]
p.Kd   = 1.2;    % derivative gain [V s/rad]
p.Tf   = 2e-3;   % derivative filter time constant [s]
p.anti_windup = true;   % switched off only for the comparison in pid_design
p.Ts   = 1e-3;   % control period [s]
end
