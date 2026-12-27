%MOTOR_ANALYSIS Analyze the servo motor and a plain P controller. No board needed.
%   The PID that runs on the board is analyzed in pid_design.
p = servo_params();
[A, B] = servo_model(p);
s = tf('s');

%% Voltage to motor speed: hand-derived transfer function vs state space
G_speed = p.Kt / ((p.L*s + p.R)*(p.J*s + p.b) + p.Kt*p.Ke);
sys = ss(A, B, eye(3), 0);

t = (0:1e-5:0.08)';
w_tf = step(G_speed, t);
w_ss = step(sys(2, 1), t);
mismatch = max(abs(w_tf - w_ss)) / max(w_tf);
assert(mismatch < 1e-6, 'transfer function and state space disagree')

%% Key numbers
gain  = p.Kt / (p.Kt*p.Ke + p.R*p.b);           % [rad/s per V]
tau_m = p.R*p.J / (p.Kt*p.Ke + p.R*p.b);        % mechanical time constant
tau_e = p.L / p.R;                              % electrical time constant
fprintf('Speed gain               : %.1f rad/s per V\n', gain)
fprintf('No-load speed at %g V    : %.0f rpm\n', p.Vmax, gain*p.Vmax*60/(2*pi))
fprintf('Stall current / torque   : %.1f A / %.2f N*m\n', p.Vmax/p.R, p.Vmax/p.R*p.Kt)
fprintf('Time constants           : mechanical %.2f ms, electrical %.2f ms\n', 1e3*tau_m, 1e3*tau_e)
fprintf('Poles of V -> speed      : %s rad/s\n', mat2str(sort(pole(G_speed))', 4))
fprintf('tf vs state space        : %.1e relative difference\n', mismatch)

%% Position loop: gain K/(s(tau_m s + 1)) with proportional control
Kp    = 80;                                     % P-only baseline [V/rad]
k_pos = gain / p.N;
wn    = sqrt(Kp*k_pos / tau_m);
zeta  = 1 / (2*sqrt(Kp*k_pos*tau_m));
G_pos = G_speed / (p.N*s);
[~, pm]       = margin(Kp*G_pos);
[~, pm_delay] = margin(Kp*G_pos*exp(-1.5*p.Ts*s));   % half-period hold + one period
fprintf('P loop, Kp = %g V/rad    : zeta %.2f, wn %.0f rad/s\n', Kp, zeta, wn)
fprintf('Phase margin             : %.1f deg, with 1.5 ms delay %.1f deg\n', pm, pm_delay)

%% Each parameter +/-20 percent
names = {'R', 'L', 'Kt', 'b', 'J'};
worst = inf;
fig = figure('Visible', 'off', 'Position', [0 0 1100 750]);
tiledlayout(2, 2)

nexttile, hold on
for k = 1:numel(names)
    for f = [0.8 1.2]
        q = p;
        q.(names{k}) = f * p.(names{k});
        q.Ke = q.Kt;                    % the same physical constant in SI
        Gq = q.Kt / ((q.L*s + q.R)*(q.J*s + q.b) + q.Kt*q.Ke);
        plot(1e3*t, step(Gq, t), 'Color', [0.7 0.7 0.7])
        [~, m] = margin(Kp*Gq/(q.N*s)*exp(-1.5*p.Ts*s));
        worst = min(worst, m);
    end
end
plot(1e3*t, w_ss, 'b', 'LineWidth', 1.5)
title('Motor speed, 1 V step (gray: \pm20% parameters)')
xlabel('Time [ms]'), ylabel('Speed [rad/s]'), grid on
fprintf('Worst phase margin       : %.1f deg with one parameter off by 20%%\n', worst)

nexttile
i_ss = step(sys(1, 1), t);
plot(1e3*t, i_ss, 'LineWidth', 1.5)
title('Motor current, 1 V step')
xlabel('Time [ms]'), ylabel('Current [A]'), grid on

nexttile([1 2])
w = logspace(0, 4, 500);
[mag, ph]   = bode(Kp*G_pos, w);
[~, ph_del] = bode(Kp*G_pos*exp(-1.5*p.Ts*s), w);
yyaxis left
semilogx(w, 20*log10(squeeze(mag)), 'LineWidth', 1.5), ylabel('Magnitude [dB]')
yyaxis right
semilogx(w, squeeze(ph), w, squeeze(ph_del), '--', 'LineWidth', 1.5), ylabel('Phase [deg]')
ylim([-360 0])
title('Open position loop (dashed: with 1.5 ms delay)')
xlabel('Frequency [rad/s]'), grid on

root = fileparts(fileparts(mfilename('fullpath')));
exportgraphics(fig, fullfile(root, 'docs', 'images', 'motor_analysis.png'), 'Resolution', 110)
close(fig)
