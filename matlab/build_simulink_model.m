%BUILD_SIMULINK_MODEL Build the motor in Simulink from integrators and gains,
%   then compare it with the state-space model. Saved as build/servo_motor.slx.
p = servo_params();
[~, ~, Ad, Bd] = servo_model(p);
root = fileparts(fileparts(mfilename('fullpath')));
m = 'servo_motor';
if bdIsLoaded(m), close_system(m, 0); end
new_system(m);

add = @(lib, name, pos, varargin) add_block(['simulink/' lib], [m '/' name], ...
    'Position', pos, varargin{:});
wire = @(a, b) add_line(m, a, b, 'autorouting', 'smart');

add('Sources/Step',              'Voltage',   [ 30  95  60 125], 'Time', '0', 'After', '6')
add('Math Operations/Sum',       'Sum V',     [110  95 140 125], 'Inputs', '+--')
add('Math Operations/Gain',      '1 over L',  [170  95 210 125], 'Gain', '1/p.L')
add('Continuous/Integrator',     'Current',   [240  95 270 125])
add('Math Operations/Gain',      'Kt',        [310  95 350 125], 'Gain', 'p.Kt')
add('Math Operations/Sum',       'Sum T',     [390  95 420 125], 'Inputs', '+-')
add('Math Operations/Gain',      '1 over J',  [450  95 490 125], 'Gain', '1/p.J')
add('Continuous/Integrator',     'Speed',     [520  95 550 125])
add('Math Operations/Gain',      '1 over N',  [600  95 640 125], 'Gain', '1/p.N')
add('Continuous/Integrator',     'Angle',     [670  95 700 125])
add('Math Operations/Gain',      'R',         [240 170 280 200], 'Gain', 'p.R', 'Orientation', 'left')
add('Math Operations/Gain',      'Ke',        [380 230 420 260], 'Gain', 'p.Ke', 'Orientation', 'left')
add('Math Operations/Gain',      'b',         [520 170 560 200], 'Gain', 'p.b', 'Orientation', 'left')
add('Sources/Step',              'Load',      [310 300 340 330], 'Time', '0.05', 'After', '0.5')
add('Math Operations/Gain',      'Load over N', [360 300 400 330], 'Gain', '1/p.N')
add('Math Operations/Sum',       'Sum L',     [450 170 480 200], 'Inputs', '++', 'Orientation', 'left')
add('Signal Routing/Mux',        'Mux',       [760  80 765 140], 'Inputs', '3')
add('Sinks/To Workspace',        'Log',       [800  95 860 125], 'VariableName', 'x', ...
    'SaveFormat', 'Array', 'SampleTime', 'p.Ts')

wire('Voltage/1', 'Sum V/1'),   wire('Sum V/1', '1 over L/1')
wire('1 over L/1', 'Current/1'), wire('Current/1', 'Kt/1')
wire('Current/1', 'R/1'),       wire('R/1', 'Sum V/2')
wire('Kt/1', 'Sum T/1'),        wire('Sum T/1', '1 over J/1')
wire('1 over J/1', 'Speed/1'),  wire('Speed/1', '1 over N/1')
wire('Speed/1', 'Ke/1'),        wire('Ke/1', 'Sum V/3')
wire('Speed/1', 'b/1'),         wire('b/1', 'Sum L/1')
wire('Load/1', 'Load over N/1'), wire('Load over N/1', 'Sum L/2')
wire('Sum L/1', 'Sum T/2')
wire('1 over N/1', 'Angle/1')
wire('Current/1', 'Mux/1'), wire('Speed/1', 'Mux/2'), wire('Angle/1', 'Mux/3')
wire('Mux/1', 'Log/1')

set_param(m, 'StopTime', '0.1', 'Solver', 'ode45', 'RelTol', '1e-8', 'MaxStep', '1e-4')
if ~isfolder(fullfile(root, 'build')), mkdir(fullfile(root, 'build')); end
save_system(m, fullfile(root, 'build', [m '.slx']));

out = sim(m, 'SrcWorkspace', 'current');
x = zeros(3, 101);
for k = 1:100
    load_torque = 0.5 * (k > 50);
    x(:, k+1) = Ad*x(:, k) + Bd*[6; load_torque];
end
err = max(abs(out.x' - x), [], 2) ./ max(abs(x), [], 2);
fprintf('Simulink vs state space  : %.1e / %.1e / %.1e (current / speed / angle)\n', err)
assert(all(err < 1e-4), 'Simulink and state space disagree')
close_system(m, 0)
