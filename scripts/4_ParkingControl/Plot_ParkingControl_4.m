%% Assignment 4 - Parking gate: simulate the Simulink model and plot the results
% How it works:
%   1. A COPY of the model is created (the original file is never modified).
%   2. Signal logging and state-activity logging are enabled on the copy,
%      so no "To Workspace" block has to be added by hand.
%   3. The copy is simulated for 300 s and all the figures are saved as
%      .png (for the report) and .fig (to be edited again in MATLAB).
%
% Put this file in the same folder as Assignment_4_FINALE.slx.

clear; close all; clc

%% User settings
srcModel       = 'Assignment_4_FINALE';   % original model (without extension)
logModel       = 'Assignment_4_logging';  % copy with logging enabled
x0Fixed        = [];      % [] = random initial position, as in the model
                          % -15 = same nominal position for every car
runSensitivity = true;    % extra runs with x0 = -15 and x0 = -15 +/- 2*sigma
stopTime       = 300;     % simulation time [s]

thisFolder = fileparts(mfilename('fullpath'));
if isempty(thisFolder)
    thisFolder = pwd;
end
cd(thisFolder)
outFolder = fullfile(thisFolder, 'figures_assignment_4');
if ~isfolder(outFolder)
    mkdir(outFolder)
end

%% Create the copy of the model
srcFile = fullfile(thisFolder, [srcModel '.slx']);
logFile = fullfile(thisFolder, [logModel '.slx']);
assert(isfile(srcFile), '%s.slx was not found in %s', srcModel, thisFolder)

if bdIsLoaded(logModel)
    close_system(logModel, 0)
end
copyfile(srcFile, logFile, 'f')
load_system(logFile)
set_param(logModel, 'EnablePacing', 'off')   % run as fast as possible

%% Enable signal logging on the output ports of the three charts
% {block name, output port number, logging name}
signals = {
    'Vehicle',         1, 'pos'
    'Vehicle',         2, 'car_waiting'
    'Vehicle',         3, 'car_passed'
    'Gate controller', 1, 'command'
    'Gate motion',     1, 'alpha'
    'Gate motion',     2, 'w'
    'Gate motion',     3, 'theta'
    'Gate motion',     4, 'gate_up'
    };

for k = 1:size(signals, 1)
    ports = get_param([logModel '/' signals{k, 1}], 'PortHandles');
    port  = ports.Outport(signals{k, 2});
    set_param(port, 'DataLogging', 'on')
    set_param(port, 'DataLoggingNameMode', 'Custom')
    set_param(port, 'DataLoggingName', ['a4_' signals{k, 3}])
end

%% Enable state-activity logging for every state of every chart
% {chart block name, short key, states in the order used on the y axis}
charts = {
    'Vehicle', 'Vehicle', {'IDLE', 'APPROACHING', 'STOP', 'PASS', 'PASSED'}
    'Gate controller', 'Controller', {'DOWN', 'RAISING', 'UP', 'LOWERING'}
    'Gate motion', 'Motion', {'GATE_DOWN', 'ACCELERATION_UP', 'STEADYSTATE_UP', ...
        'DECELERATION_UP', 'GATE_UP', 'ACCELERATION_DOWN', 'STEADYSTATE_DOWN', ...
        'DECELERATION_DOWN'}
    };

for c = 1:size(charts, 1)
    chart = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [logModel '/' charts{c, 1}]);
    assert(~isempty(chart), 'Chart "%s" not found', charts{c, 1})
    for s = 1:numel(charts{c, 3})
        state = find(chart, '-isa', 'Stateflow.State', 'Name', charts{c, 3}{s});
        assert(~isempty(state), 'State "%s" not found', charts{c, 3}{s})
        state.LoggingInfo.DataLogging = true;
        state.LoggingInfo.NameMode    = 'Custom';
        state.LoggingInfo.LoggingName = [charts{c, 2} '__' charts{c, 3}{s}];
    end
end

save_system(logModel)

%% Run the simulation
simIn = Simulink.SimulationInput(logModel);
simIn = simIn.setModelParameter('SignalLogging', 'on', ...
    'SignalLoggingName', 'logsout', 'StopTime', num2str(stopTime));
if ~isempty(x0Fixed)
    block = [logModel '/Random init pos'];
    simIn = simIn.setBlockParameter(block, 'Mean', num2str(x0Fixed, 10), ...
                                    block, 'Variance', '0');
end
out  = sim(simIn);
logs = out.logsout;

%% Extract the data on a common time vector
first = logs.get('a4_pos');
t     = first.Values.Time(:);
dt    = t(2) - t(1);

pos        = onGrid(logs, 'a4_pos', t);
carWaiting = onGrid(logs, 'a4_car_waiting', t);
carPassed  = onGrid(logs, 'a4_car_passed', t);
command    = onGrid(logs, 'a4_command', t);
alpha      = onGrid(logs, 'a4_alpha', t);
w          = onGrid(logs, 'a4_w', t);
theta      = onGrid(logs, 'a4_theta', t);
gateUp     = onGrid(logs, 'a4_gate_up', t);

% active.<chart>.<state> is a logical vector (true when the state is active)
active = struct();
for c = 1:size(charts, 1)
    for s = 1:numel(charts{c, 3})
        name = charts{c, 3}{s};
        active.(charts{c, 2}).(name) = onGrid(logs, [charts{c, 2} '__' name], t) > 0.5;
    end
end

%% Plot settings
blue   = [31 78 154] / 255;
red    = [214 39 40] / 255;
orange = [217 130 0] / 255;

gateSignals = {theta, w, alpha};
gateLimits  = {[0 90], [-3 3], [-0.5 0.5]};
gateAxes    = {[-6 99], [-3.6 3.6], [-0.65 0.65]};
gateLabels  = {'\theta [deg]', '\omega [deg/s]', '\alpha [deg/s^2]'};

%% Figure 1 - Same signals shown by the Simulink Scope
fig = newFigure('Scope signals', 900, 800);
tl  = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
scopeSignals = {theta, w, alpha, pos};
scopeLabels  = {'\theta [deg]', '\omega [deg/s]', '\alpha [deg/s^2]', 'Position [m]'};
for k = 1:4
    ax = nexttile(tl);
    stairs(ax, t, scopeSignals{k}, 'Color', blue, 'LineWidth', 1.5)
    grid(ax, 'on')
    ylabel(ax, scopeLabels{k})
    xlim(ax, [0 stopTime])
end
xlabel(ax, 'Time [s]')
title(tl, 'Simulation signals')
saveFigure(fig, outFolder, 'scope_assignment_4')

%% Figure 2 - Gate angle, speed and acceleration with their limits
fig = newFigure('Gate results', 900, 680);
tl  = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
for k = 1:3
    ax = nexttile(tl);
    hold(ax, 'on')
    if k == 3
        stairs(ax, t, gateSignals{k}, 'Color', blue, 'LineWidth', 1.6)
    else
        plot(ax, t, gateSignals{k}, 'Color', blue, 'LineWidth', 1.6)
    end
    yline(ax, gateLimits{k}, '--', 'Color', red, 'LineWidth', 1.2)
    grid(ax, 'on'); box(ax, 'on')
    xlim(ax, [0 stopTime]); ylim(ax, gateAxes{k})
    ylabel(ax, gateLabels{k})
end
xlabel(ax, 'Time [s]')
title(tl, 'Gate motion (dashed lines = limits)')
saveFigure(fig, outFolder, 'gate_results_assignment_4')

%% Figure 3 - A single raising and a single lowering motion
fig = newFigure('Gate profile', 900, 660);
tl  = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
startIndex = [find(active.Motion.ACCELERATION_UP, 1), ...
              find(active.Motion.ACCELERATION_DOWN, 1)];
columnName = {'Raising', 'Lowering'};
nSamples   = round(36 / dt);      % each motion lasts 36 s
for col = 1:numel(startIndex)
    idx = startIndex(col) : min(startIndex(col) + nSamples, numel(t));
    tt  = t(idx) - t(idx(1));
    for row = 1:3
        ax = nexttile(tl, (row - 1) * 2 + col);
        hold(ax, 'on')
        if row == 3
            stairs(ax, tt, gateSignals{row}(idx), 'Color', blue, 'LineWidth', 2)
        else
            plot(ax, tt, gateSignals{row}(idx), 'Color', blue, 'LineWidth', 2)
        end
        yline(ax, gateLimits{row}, '--', 'Color', red, 'LineWidth', 1.2)
        xline(ax, [6 30], ':', 'Color', [0.45 0.45 0.45])   % end of each phase
        grid(ax, 'on'); box(ax, 'on')
        xlim(ax, [-2 38]); ylim(ax, gateAxes{row}); xticks(ax, 0:6:36)
        if row == 1, title(ax, columnName{col}); end
        if col == 1, ylabel(ax, gateLabels{row}); end
        if row == 3, xlabel(ax, 'Time from the start of the motion [s]'); end
    end
end
saveFigure(fig, outFolder, 'gate_profile_assignment_4')

%% Figure 4 - Active state of each chart in time
fig = newFigure('Active states', 900, 800);
tl  = tiledlayout(fig, 17, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
tileHeight = [5 4 8];
chartTitle = {'Vehicle', 'Gate controller', 'Gate motion'};
for c = 1:size(charts, 1)
    names = charts{c, 3};
    level = nan(size(t));
    for s = 1:numel(names)
        level(active.(charts{c, 2}).(names{s})) = s;
    end
    ax = nexttile(tl, [tileHeight(c) 1]);
    stairs(ax, t, level, 'Color', blue, 'LineWidth', 1.6)
    grid(ax, 'on'); box(ax, 'on')
    set(ax, 'TickLabelInterpreter', 'none', 'FontSize', 9)
    yticks(ax, 1:numel(names)); yticklabels(ax, names)
    ylim(ax, [0.5 numel(names) + 0.5]); xlim(ax, [0 stopTime])
    title(ax, chartTitle{c})
end
xlabel(ax, 'Time [s]')
saveFigure(fig, outFolder, 'active_states_assignment_4')

%% Passages and waiting times
arrival   = t(diff([0; carWaiting > 0.5]) ==  1);   % car_waiting goes 0 -> 1
departure = t(diff([0; carWaiting > 0.5]) == -1);   % car_waiting goes 1 -> 0
detected  = t(diff([0; carPassed  > 0.5]) ==  1);   % car_passed goes 0 -> 1

nCars = numel(arrival);
Departure = nan(nCars, 1);  Departure(1:numel(departure)) = departure;
Detected  = nan(nCars, 1);  Detected(1:numel(detected))   = detected;
Waiting   = Departure - arrival;

passageTable = table((1:nCars)', arrival, Departure, Detected, Waiting, ...
    'VariableNames', {'Car', 'Arrival_s', 'Departure_s', 'PassageDetected_s', 'Waiting_s'});

%% Figure 5 - Car position and waiting intervals
fig = newFigure('Car position', 900, 450);
ax  = axes(fig);
hold(ax, 'on')
hWait = gobjects(0);
for k = 1:nCars
    tEnd = Departure(k);
    if isnan(tEnd), tEnd = stopTime; end
    h = xregion(ax, arrival(k), tEnd, 'FaceColor', orange, 'FaceAlpha', 0.18);
    if k == 1, hWait = h; end
    if isnan(Departure(k))
        label = sprintf('car %d\n(waiting)', k);
    else
        label = sprintf('car %d\n%.1f s', k, Waiting(k));
    end
    text(ax, (arrival(k) + tEnd) / 2, 11, label, ...
        'HorizontalAlignment', 'center', 'FontSize', 9)
end
posPlot = pos;
posPlot([diff(pos) < -5; false]) = NaN;   % break the line when a new car appears
hPos  = plot(ax, t, posPlot, 'Color', blue, 'LineWidth', 2);
hGate = yline(ax, 0, '--', 'Color', red, 'LineWidth', 1.2);
hEnd  = yline(ax, 3, ':', 'Color', [0.35 0.35 0.35], 'LineWidth', 1.2);
grid(ax, 'on'); box(ax, 'on')
xlim(ax, [0 stopTime + 12]); ylim(ax, [min(pos) - 2, max(pos) + 4])
xlabel(ax, 'Time [s]'); ylabel(ax, 'Position [m]')
title(ax, 'Car position and waiting intervals')
legend(ax, [hWait hPos hGate hEnd], ...
    {'Car waiting', 'Car position', 'Gate (0 m)', 'Passage detected (3 m)'}, ...
    'Location', 'southoutside', 'Orientation', 'horizontal')
saveFigure(fig, outFolder, 'car_position_assignment_4')

%% Figure 6 - Flags and command exchanged between the charts
fig = newFigure('Flags and command', 900, 700);
tl  = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
flagSignals = {carWaiting, carPassed, gateUp, command};
flagNames   = {'car_waiting', 'car_passed', 'gate_up', 'command'};
flagAxes    = {[-0.2 1.2], [-0.2 1.2], [-0.2 1.2], [-0.65 0.65]};
for k = 1:4
    ax = nexttile(tl);
    stairs(ax, t, flagSignals{k}, 'Color', blue, 'LineWidth', 1.5)
    grid(ax, 'on')
    xlim(ax, [0 stopTime]); ylim(ax, flagAxes{k})
    title(ax, flagNames{k}, 'Interpreter', 'none')
end
xlabel(ax, 'Time [s]')
saveFigure(fig, outFolder, 'flags_assignment_4')

%% Numerical results (Command Window)
fprintf('\n===== PASSAGES AND WAITING TIMES =====\n')
disp(passageTable)
writetable(passageTable, fullfile(outFolder, 'waiting_times_assignment_4.csv'))

fprintf('Completed passages : %d\n', numel(detected))
fprintf('Mean waiting time  : %.1f s\n', mean(Waiting, 'omitnan'))
fprintf('theta range        : [%.2f, %.2f] deg\n', min(theta), max(theta))
fprintf('max |omega|        : %.2f deg/s\n', max(abs(w)))
fprintf('max |alpha|        : %.2f deg/s^2\n', max(abs(alpha)))
fprintf('theta at the end   : %.1f deg\n', theta(end))

fprintf('\n===== ROWS FOR THE LATEX TABLE =====\n')
for k = 1:nCars
    if isnan(Waiting(k))
        waitText = 'still waiting';
    else
        waitText = latexNumber(Waiting(k));
    end
    fprintf('%d & %s & %s & %s & %s \\\\\n', k, latexNumber(arrival(k)), ...
        latexNumber(Departure(k)), latexNumber(Detected(k)), waitText)
end

% Decomposition of the waiting time of the second car (equation in the report)
if nCars >= 2 && ~isnan(Departure(2)) && ~isempty(detected)
    tClosed = t(find(active.Motion.GATE_DOWN & t >= arrival(2), 1));
    tRaise  = t(find(active.Controller.RAISING & t >= tClosed, 1));
    fprintf('\n===== SECOND CAR =====\n')
    fprintf('Arrival after previous passage detection: %.1f s\n', arrival(2) - detected(1))
    fprintf('Gate angle when the car arrives         : %.1f deg\n', theta(find(t >= arrival(2), 1)))
    fprintf('t_wait = (%.1f - %.1f) + %.1f + %.1f = %.1f s\n', ...
        tClosed, arrival(2), tRaise - tClosed, Departure(2) - tRaise, Waiting(2))
end

%% Sensitivity to the initial position of the car
if runSensitivity
    fprintf('\n===== SENSITIVITY TO x0 =====\n')
    block = [logModel '/Random init pos'];
    for x0 = [-15 - 2*sqrt(5), -15, -15 + 2*sqrt(5)]
        simCase = simIn.setBlockParameter(block, 'Mean', num2str(x0, 10), ...
                                          block, 'Variance', '0');
        outCase = sim(simCase);
        waiting = onGrid(outCase.logsout, 'a4_car_waiting', t) > 0.5;
        passed  = onGrid(outCase.logsout, 'a4_car_passed', t) > 0.5;
        up      = t(diff([0; waiting]) ==  1);
        down    = t(diff([0; waiting]) == -1);
        waits   = down - up(1:numel(down));
        fprintf('x0 = %6.2f m | passages: %d | waiting times [s]: %s\n', ...
            x0, sum(diff([0; passed]) == 1), mat2str(round(waits', 1)))
    end
end

close_system(logModel, 0)
fprintf('\nFigures saved in: %s\n', outFolder)

%% Local functions
function y = onGrid(logs, name, t)
% Read a logged element and hold its value on the time vector t
element = logs.get(name);
assert(~isempty(element), 'Element "%s" was not logged', name)
time = element.Values.Time(:);
data = double(squeeze(element.Values.Data));
data = data(:);
[time, iu] = unique(time, 'last');
if isscalar(time)                       % signal that never changes
    y = repmat(data(iu), size(t));
else
    y = interp1(time, data(iu), t + 1e-6, 'previous', 'extrap');
end
end

function fig = newFigure(name, width, height)
% White figure with light theme, independent of the MATLAB desktop theme
fig = figure('Name', name, 'Color', 'w', 'Position', [100 60 width height]);
if ~isMATLABReleaseOlderThan('R2025a')
    theme(fig, 'light')
end
end

function saveFigure(fig, folder, name)
% Save a figure both as image and as editable MATLAB figure
exportgraphics(fig, fullfile(folder, [name '.png']), 'Resolution', 250)
savefig(fig, fullfile(folder, [name '.fig']))
end

function s = latexNumber(value)
% Format a number for the LaTeX table ("--" if not available)
if isnan(value)
    s = '--';
else
    s = sprintf('$%.1f$', value);
end
end
