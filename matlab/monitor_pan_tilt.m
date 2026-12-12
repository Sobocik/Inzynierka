function T = monitor_pan_tilt(port, minutes, saveCsv)
%MONITOR_PAN_TILT Collect STM32 telemetry, then plot the recorded results.
% Usage from the project directory:
%   addpath('matlab'); T = monitor_pan_tilt('COM4', 2);
% Add true as a third argument to save a CSV copy.
% Close the serial monitor before running this function.

if nargin < 1 || isempty(port)
    port = 'COM4';
end
if nargin < 2 || isempty(minutes)
    minutes = 2;
end
if nargin < 3 || isempty(saveCsv)
    saveCsv = false;
end

baudRate = 115200;
serial = serialport(port, baudRate, 'Timeout', 2);
configureTerminator(serial, 'LF');
flush(serial);
serialCleanup = onCleanup(@() delete(serial)); %#ok<NASGU>

fprintf('Otwarty port %s, %u baud. Zbieranie danych przez %.1f min.\n', ...
    port, baudRate, minutes);
fprintf('Wykresy pojawią się po zakończeniu zbierania próbek.\n');

records = struct('host_time', {}, 'seconds', {}, 'lidar_cm', {}, ...
    'radar_cm', {}, 'radar_speed_cms', {}, 'radar_present', {}, ...
    'radar_motion', {}, 'system_state', {}, 'map_phase', {}, ...
    'background_coverage_percent', {}, 'background_ready', {}, ...
    'verify_result', {}, 'verify_source', {}, 'pan_deg', {}, ...
    'target_angle_deg', {}, 'target_distance_cm', {}, ...
    'confirmed_target', {});
stateTimes = zeros(0, 1);
stateNames = strings(0, 1);
currentRecord = 0;
linesRead = 0;
summaryCount = 0;
trackingCount = 0;
summaryErrors = 0;
trackingErrors = 0;
runClock = tic;
while toc(runClock) < minutes * 60
    if serial.NumBytesAvailable == 0
        pause(0.02);
        continue;
    end

    try
        line = strtrim(readline(serial));
    catch
        continue;
    end
    linesRead = linesRead + 1;

    if contains(line, '[FSM]')
        eventState = parseStateEvent(line);
        if strlength(eventState) > 0
            [stateTimes, stateNames] = appendState(stateTimes, stateNames, ...
                toc(runClock), eventState);
        end
    end

    if contains(line, '[SYS]') && contains(line, '[PAN]')
        summary = parseSummary(line, toc(runClock));
        if isempty(fieldnames(summary))
            summaryErrors = summaryErrors + 1;
            if summaryErrors <= 3
                fprintf('Nie rozpoznano wiersza pomiarowego: %s\n', line);
            end
            continue;
        end

        row = mergeRecords(summary, emptyTracking());
        records(end + 1, 1) = row; %#ok<AGROW>
        [stateTimes, stateNames] = appendState(stateTimes, stateNames, ...
            row.seconds, row.system_state);
        currentRecord = numel(records);
        summaryCount = summaryCount + 1;
        if mod(summaryCount, 10) == 0
            fprintf('Zebrano %u próbek...\n', summaryCount);
        end
    elseif contains(line, '[TRACKING]') && currentRecord > 0
        tracking = parseTracking(line);
        if ~isempty(fieldnames(tracking))
            % The firmware retains the last target position during LOCALIZE.
            % Plot a confirmed bearing only while TRACK is actively updating it.
            if records(currentRecord).system_state ~= "TRACK"
                tracking.target_angle_deg = NaN;
                tracking.target_distance_cm = NaN;
                tracking.confirmed_target = false;
            end
            records(currentRecord) = mergeRecords(records(currentRecord), tracking);
            trackingCount = trackingCount + 1;
            currentRecord = 0;
        else
            trackingErrors = trackingErrors + 1;
            if trackingErrors <= 3
                fprintf('Nie rozpoznano wiersza śledzenia: %s\n', line);
            end
            currentRecord = 0;
        end
    end
end

fprintf('Odebrane linie: %u, próbki pomiarowe: %u, wiersze śledzenia: %u.\n', ...
    linesRead, summaryCount, trackingCount);
if isempty(records)
    T = table();
    warning('Brak próbek. Sprawdź, czy płytka wysyła telemetrię, czy port COM jest właściwy i czy Serial Monitor jest zamknięty.');
    return;
end

T = struct2table(records);
if isempty(stateTimes)
    stateTimes = T.seconds(1);
    stateNames = T.system_state(1);
end
if stateTimes(end) < minutes * 60
    stateTimes(end + 1, 1) = minutes * 60;
    stateNames(end + 1, 1) = stateNames(end);
end

firmwareStates = ["SCAN", "VERIFY", "LOCALIZE", "TRACK", "LOST"];
stateLabels = ["SKAN", "WERYFIKACJA", "LOKALIZACJA", ...
    "ŚLEDZENIE", "STRATA"];
stateCodes = zeros(size(stateNames));
for k = 1:numel(firmwareStates)
    stateCodes(stateNames == firmwareStates(k)) = k;
end

fig = figure('Name', 'Sobocik — stany i śledzenie', 'NumberTitle', 'off');
layout = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

axState = nexttile(layout);
stairs(axState, stateTimes, stateCodes, 'LineWidth', 1.5);
grid(axState, 'on'); ylim(axState, [0.5 numel(stateLabels) + 0.5]);
yticks(axState, 1:numel(stateLabels)); yticklabels(axState, cellstr(stateLabels));
xlabel(axState, 'Czas od rozpoczęcia pomiaru [s]');
ylabel(axState, 'Stan systemu'); title(axState, 'Przebieg stanów FSM');
xlim(axState, [0 minutes * 60]);

axAngle = nexttile(layout);
yyaxis(axAngle, 'left');
plot(axAngle, T.seconds, T.target_angle_deg, 's', ...
    'DisplayName', 'Kąt potwierdzonego celu', 'LineStyle', 'none');
hold(axAngle, 'on');
plot(axAngle, T.seconds, T.pan_deg, '-', ...
    'DisplayName', 'PAN — kąt zadany', 'LineWidth', 1.0);
ylim(axAngle, [0 180]);
ylabel(axAngle, 'Kąt [°]');

yyaxis(axAngle, 'right');
plot(axAngle, T.seconds, T.target_distance_cm, '-o', ...
    'DisplayName', 'Odległość potwierdzonego celu', ...
    'LineWidth', 1.0, 'MarkerSize', 4);
validDistances = T.target_distance_cm(isfinite(T.target_distance_cm));
if ~isempty(validDistances)
    distanceMax = max(200, ceil(max(validDistances) * 1.1 / 20) * 20);
    ylim(axAngle, [0 distanceMax]);
end
ylabel(axAngle, 'Odległość [cm]');

hold(axAngle, 'off'); grid(axAngle, 'on');
xlabel(axAngle, 'Czas od rozpoczęcia pomiaru [s]');
title(axAngle, 'Kąt, odległość celu i pozycja PAN');
legend(axAngle, 'Location', 'best'); xlim(axAngle, [0 minutes * 60]);

if saveCsv
    fileName = sprintf('sobocik_log_%s.csv', datestr(now, 'yyyymmdd_HHMMSS'));
    filePath = fullfile(pwd, fileName);
    writetable(T, filePath);
    fprintf('Zapisano %u próbek do:\n%s\n', height(T), filePath);
else
    fprintf('Zebrano %u próbek. Dane są w tabeli T w Workspace MATLAB-a.\n', height(T));
end
end

function state = parseStateEvent(line)
startToken = regexp(char(line), '\[FSM\] t=\d+ seq=\d+ START STATE=(\w+)', 'tokens', 'once');
if ~isempty(startToken)
    state = string(startToken{1});
    return;
end
transitionToken = regexp(char(line), ...
    '\[FSM\] t=\d+ seq=\d+ \w+ -> (\w+) PREVIOUS_MS=', 'tokens', 'once');
if isempty(transitionToken)
    state = "";
else
    state = string(transitionToken{1});
end
end

function [times, names] = appendState(times, names, time, state)
state = string(state);
if isempty(names) || names(end) ~= state
    times(end + 1, 1) = time;
    names(end + 1, 1) = state;
end
end

function row = parseSummary(line, seconds)
lidar = tokens(line, '\[LiDAR\] Dyst:(\d+) cm S:\d+ (\w+) age:\d+ ms', 2);
radar = tokens(line, '\[RADAR\] Obiekt:(\d+) Dyst:(---|\d+) cm Predk:(---|-?\d+) cm/s Ruch:(\d+) (\w+) age:\d+ ms', 5);
system = tokens(line, '\[SYS\] Stan:(\w+) MAP:(\w+) BG:(\d+)/181 COVER:(\d+\.\d+)% READY:(\d+) HERE:(\d+) BG_CM:(\d+) CONF:(\d+) FAULT:(\d+) VERIFY:(\w+) VERIFY_N:(\d+) SRC:([A-Z+]+)', 12);
pan = tokens(line, '\[PAN\] PWM:(\d+) us Kat_zad:(\d+\.\d+) deg SCAN_DIR:([^ ]+) TILT:(\d+\.\d+) EN:(\d+)', 5);

if isempty(lidar) || isempty(radar) || isempty(system) || isempty(pan)
    row = struct();
    return;
end

lidarDistance = numberOrNaN(lidar{1});
radarDistance = numberOrNaN(radar{2});
radarSpeed = numberOrNaN(radar{3});
objectPresent = str2double(radar{1}) == 1;

row = struct( ...
    'host_time', datetime('now'), ...
    'seconds', seconds, ...
    'lidar_cm', conditionalNumber(strcmp(lidar{2}, 'OK'), lidarDistance), ...
    'radar_cm', conditionalNumber(objectPresent, radarDistance), ...
    'radar_speed_cms', conditionalNumber(objectPresent, radarSpeed), ...
    'radar_present', objectPresent, ...
    'radar_motion', logical(str2double(radar{4})), ...
    'system_state', string(system{1}), ...
    'map_phase', string(system{2}), ...
    'background_coverage_percent', str2double(system{4}), ...
    'background_ready', logical(str2double(system{5})), ...
    'verify_result', string(system{10}), ...
    'verify_source', string(system{12}), ...
    'pan_deg', str2double(pan{2}));
end

function row = parseTracking(line)
values = tokens(line, ...
    '\[TRACKING\] TARGET:(\d+) ANG:(\d+\.\d+) DIST:(\d+) RANGE:(\d+) ASSOC:(\d+)@\d+', 5);
if isempty(values)
    row = struct();
    return;
end

targetValid = str2double(values{1}) == 1;
row = struct( ...
    'target_angle_deg', conditionalNumber(targetValid, str2double(values{2})), ...
    'target_distance_cm', conditionalNumber(targetValid, str2double(values{3})), ...
    'confirmed_target', targetValid);
end

function row = mergeRecords(summary, tracking)
row = summary;
names = fieldnames(tracking);
for k = 1:numel(names)
    row.(names{k}) = tracking.(names{k});
end
end

function row = emptyTracking()
row = struct( ...
    'target_angle_deg', NaN, ...
    'target_distance_cm', NaN, ...
    'confirmed_target', false);
end

function values = tokens(line, expression, expectedCount)
values = regexp(char(line), expression, 'tokens', 'once');
if isempty(values) || numel(values) ~= expectedCount
    values = {};
end
end

function value = numberOrNaN(text)
if strcmp(text, '---')
    value = NaN;
else
    value = str2double(text);
end
end

function value = conditionalNumber(condition, number)
if condition
    value = number;
else
    value = NaN;
end
end
