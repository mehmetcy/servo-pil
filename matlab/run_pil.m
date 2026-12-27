function run_pil(portName, controller)
%RUN_PIL Close the loop: motor model in MATLAB, controller on the board.
%   run_pil("COM10") applies a 10 degree step and then a load torque, and
%   compares the board with the same loop computed entirely in MATLAB.
%   run_pil("COM10", "q15") uses the fixed-point controller on the board; the
%   MATLAB side stays in floating point.
%   A window shows the angle and voltage while the test runs. Closing it
%   does not stop the test.

if nargin < 2, controller = "float"; end
controller = validatestring(controller, {'float', 'q15'});
assert(ServoLink.crc16(uint8('123456789')) == 0x29B1)

p = servo_params();
[~, ~, Ad, Bd] = servo_model(p);
n    = 500;                              % 0.5 s of simulated time
t    = (0:n-1) * p.Ts;
ref  = deg2rad(10) * (t >= 0.01);
load_torque = 0.5 * (t >= 0.25);         % at the surface [N*m]

link = ServoLink(portName);
link.controlReset();
pc_state = [];
if strcmp(controller, 'q15')
    board_step = @(r, y) link.controlStepQ15(r, y);
    tolerance = 0.005;                   % SRV-006, share of the voltage limit
    image = 'pil_result_q15.png';
else
    board_step = @(r, y) link.controlStep(r, y);
    tolerance = 1e-4;
    image = 'pil_result.png';
end
show = live_plot(t, ref, p.Vmax);
tic
[theta, u] = simulate(board_step, show);
elapsed = toc;
[theta_pc, u_pc] = simulate(@pc_step, @(varargin) []);

%% Results
deg    = rad2deg(theta);
before = t >= 0.01 & t < 0.25;
over   = max(deg(before)) - 10;
last_outside = find(before & abs(deg - 10) > 0.2, 1, 'last');
settle = t(last_outside + 1) - 0.01;
error_ss = 10 - deg(end);
diff_u = max(abs(u - u_pc));

fprintf('PIL: %d steps, %.1f ms per step (simulated period: %g ms)\n', n, 1e3*elapsed/n, 1e3*p.Ts)
report('SRV-001', over <= 0.5,          sprintf('overshoot %.2f%%', 10*max(over, 0)))
report('SRV-002', settle <= 0.2,        sprintf('settling time %.0f ms', 1e3*settle))
report('SRV-003', abs(error_ss) <= 0.1, sprintf('steady-state error under load %.2f deg', error_ss))
report('SRV-004', max(abs(u)) <= p.Vmax, sprintf('largest command %.2f V', max(abs(u))))
report('SRV-006', diff_u <= tolerance*p.Vmax, sprintf('board vs MATLAB: %.2g V', diff_u))

fig = figure('Visible', 'off', 'Position', [0 0 1000 650]);
tiledlayout(2, 1)
nexttile
plot(1e3*t, rad2deg(ref), 'k:', 1e3*t, deg, 'b', 1e3*t, rad2deg(theta_pc), 'r--', 'LineWidth', 1.5)
ylabel('Surface angle [deg]'), grid on, xline(250, '-', '0.5 N m load')
legend('Reference', 'Board (PIL)', 'MATLAB only', 'Location', 'southeast')
title(['Processor-in-the-loop: ' controller ' PID on the STM32F070RB'])
nexttile
stairs(1e3*t, u, 'b', 'LineWidth', 1.5), hold on
stairs(1e3*t, u_pc, 'r--', 'LineWidth', 1.5)
ylabel('Motor voltage [V]'), xlabel('Simulated time [ms]'), grid on
root = fileparts(fileparts(mfilename('fullpath')));
exportgraphics(fig, fullfile(root, 'docs', 'images', image), 'Resolution', 110)
close(fig)

    function u = pc_step(r, y)
        [u, pc_state] = controller_step(r, y, pc_state, p);
    end

    function [theta, u] = simulate(step, show)
        x = zeros(3, 1);
        theta = zeros(1, n);
        u = zeros(1, n);
        for k = 1:n
            theta(k) = x(3);                                % sample
            u(k) = step(ref(k), theta(k));                  % control step
            x = Ad*x + Bd*[u(k); load_torque(k)];           % motor, 1 ms ahead
            show(t(k), theta(k), u(k));
        end
    end
end

function show = live_plot(t, ref, Vmax)
% Open the live window and return the function that adds one point to it.
fig = figure('Name', 'Servo PIL - live', 'NumberTitle', 'off');
tiledlayout(fig, 2, 1)
nexttile
plot(1e3*t, rad2deg(ref), 'k:', 'LineWidth', 1.5)
angle_line = animatedline('Color', 'b', 'LineWidth', 1.5);
ylabel('Surface angle [deg]'), grid on, axis([0 1e3*t(end) 0 12])
legend('Reference', 'Board', 'Location', 'southeast')
nexttile
voltage_line = animatedline('Color', 'b', 'LineWidth', 1.5);
ylabel('Motor voltage [V]'), xlabel('Simulated time [ms]'), grid on
axis([0 1e3*t(end) -1.1*Vmax 1.1*Vmax])
show = @add_point;

    function add_point(time, theta, u)
        if ~isvalid(fig), return, end
        addpoints(angle_line, 1e3*time, rad2deg(theta))
        addpoints(voltage_line, 1e3*time, u)
        drawnow limitrate                               % at most 20 updates/s
    end
end

function report(id, ok, text)
verdict = {'FAIL', 'PASS'};
fprintf('[%s] %s: %s\n', verdict{ok + 1}, id, text)
end
