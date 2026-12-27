%PID_DESIGN Compare P, PI and PID in simulation. No board needed.
%   The PID row uses the gains that run on the board (servo_params).
p = servo_params();
[~, ~, Ad, Bd] = servo_model(p);

%               name   Kp    Ki   Kd     gains in V/rad, V/(rad s), V s/rad
controllers = {'P',     80,    0,    0
               'PI',    80,  300,    0
               'PID', p.Kp, p.Ki, p.Kd};

%% 10 degree step at 10 ms, 0.5 N*m load at 250 ms (same test as run_pil)
n    = 500;
t    = (0:n-1) * p.Ts;
ref  = deg2rad(10) * (t >= 0.01);
load_torque = 0.5 * (t >= 0.25);
free = false(1, n);

fig = figure('Name', 'P, PI and PID', 'NumberTitle', 'off', 'Position', [100 100 1000 700]);
tiledlayout(fig, 2, 2)
colors = lines(3);
ax_angle = nexttile; hold on, grid on
plot(1e3*t, rad2deg(ref), 'k:', 'HandleVisibility', 'off')
title('Step and load'), xlabel('Time [ms]'), ylabel('Surface angle [deg]')
ax_volt = nexttile; hold on, grid on
title('Motor voltage'), xlabel('Time [ms]'), ylabel('Voltage [V]')

fprintf('%-4s %10s %10s %12s %12s %12s\n', '', 'overshoot', 'settling', 'error 0.5 s', 'margin', 'worst +/-20%')
for k = 1:size(controllers, 1)
    [name, Kp, Ki, Kd] = controllers{k, :};
    c = p;  c.Kp = Kp;  c.Ki = Ki;  c.Kd = Kd;
    [theta, u] = simulate(c, Ad, Bd, ref, load_torque, free);
    deg = rad2deg(theta);
    plot(ax_angle, 1e3*t, deg, 'Color', colors(k, :), 'LineWidth', 1.5, 'DisplayName', name)
    plot(ax_volt, 1e3*t, u, 'Color', colors(k, :), 'LineWidth', 1.5, 'DisplayName', name)

    before = t >= 0.01 & t < 0.25;
    settle = t(find(before & abs(deg - 10) > 0.2, 1, 'last') + 1) - 0.01;
    settle_text = sprintf('%.0f ms', 1e3*settle);
    if settle >= 0.24, settle_text = '> 240 ms'; end   % still outside when the load arrives
    [pm, worst] = phase_margin(c);
    fprintf('%-4s %9.2f%% %10s %8.3f deg %8.1f deg %8.1f deg\n', ...
        name, 10*(max(deg(before)) - 10), settle_text, 10 - deg(end), pm, worst)
end
fprintf('%-4s %9s%% %7s ms %8s deg %21s deg\n', 'Req', '<= 5', '<= 200', '<= 0.1', '>= 45')
legend(ax_angle, 'Location', 'southeast'), legend(ax_volt)

%% Windup: the surface is jammed at 0 degrees for 1 s, then released
n    = 3000;
t    = (0:n-1) * p.Ts;
ref  = deg2rad(10) * ones(1, n);
jam  = t < 1;
nexttile([1 2]), hold on, grid on
plot(t, rad2deg(ref), 'k:', 'HandleVisibility', 'off')
for anti_windup = [false true]
    c.anti_windup = anti_windup;                     % c is still the PID
    [theta, ~, integral] = simulate(c, Ad, Bd, ref, zeros(1, n), jam);
    label = {'PID without anti-windup', 'PID with anti-windup'};
    plot(t, rad2deg(theta), 'LineWidth', 1.5, 'DisplayName', label{anti_windup + 1})
    fprintf('Jam, %-24s: integral at release %5.1f V, largest angle %5.1f deg\n', ...
        label{anti_windup + 1}, integral(find(jam, 1, 'last')), max(rad2deg(theta)))
end
title('Surface jammed for 1 s, then released'), xlabel('Time [s]'), ylabel('Surface angle [deg]')
legend('Location', 'northeast')

root = fileparts(fileparts(mfilename('fullpath')));
exportgraphics(fig, fullfile(root, 'docs', 'images', 'pid_comparison.png'), 'Resolution', 110)

function [theta, u, integral] = simulate(p, Ad, Bd, ref, load_torque, jam)
n = numel(ref);
[theta, u, integral] = deal(zeros(1, n));
x = zeros(3, 1);
state = [];
for k = 1:n
    theta(k) = x(3);
    [u(k), state] = controller_step(ref(k), theta(k), state, p);
    integral(k) = state.integral;
    x = Ad*x + Bd*[u(k); load_torque(k)];
    if jam(k), x(2:3) = 0; end                       % the surface cannot move
end
end

function [nominal, worst] = phase_margin(p)
% Linear margin with the same 1.5 ms delay as motor_analysis.
s = tf('s');
C = p.Kp + p.Ki/s + p.Kd*s/(p.Tf*s + 1);
[~, nominal] = margin(C * plant(p));
worst = nominal;
for name = {'R', 'L', 'Kt', 'b', 'J'}
    for f = [0.8 1.2]
        q = p;
        q.(name{1}) = f * p.(name{1});
        q.Ke = q.Kt;
        [~, m] = margin(C * plant(q));
        worst = min(worst, m);
    end
end
    function G = plant(q)
        G = q.Kt / ((q.L*s + q.R)*(q.J*s + q.b) + q.Kt*q.Ke) / (q.N*s) * exp(-1.5*q.Ts*s);
    end
end
