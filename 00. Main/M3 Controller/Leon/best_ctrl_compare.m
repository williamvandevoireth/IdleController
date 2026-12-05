
%% Vergleich Controller 0013 und 0014
% Drehzahl, Throttle, Throttle-Aenderungsrate, Zuendwinkel und Integrator

clear;
clc;
close all;

%% 1. Ordner und Dateien bestimmen

here = fileparts(mfilename('fullpath'));
tb = fileparts(here);
results = fullfile(tb, 'TestBench_3011', 'results3011');

testNames = ["ctrltest_0013", "ctrltest_0014"];
files = fullfile(results, testNames + ".mat");

if ~isfolder(results)
    error('Ordner nicht gefunden: %s', results);
end

for k = 1:numel(files)
    if ~isfile(files(k))
        error('Datei nicht gefunden: %s', files(k));
    end
end

%% 2. Mögliche Signalnamen
% Falls deine Signale anders heißen, kannst du diese Listen erweitern.

candidates.throttle = [ ...
    "throttle", "throt", "throttle_angle", ...
    "throttle_pos", "alpha_throttle", "u_throttle", "drossel"];

candidates.ignition = [ ...
    "ignition", "ign", "ignition_angle", ...
    "spark", "phi_ign", "zund", "zünd"];

candidates.integrator = [ ...
    "integrator", "integral", "i_term", ...
    "int_state", "controller_i"];

%% 3. Daten laden und Signale identifizieren

emptySignal = struct('t', [], 'y', [], 'name', "");

D = repmat(struct( ...
    'name', "", ...
    'omegaActual', emptySignal, ...
    'omegaDesired', emptySignal, ...
    'throttle', emptySignal, ...
    'ignition', emptySignal, ...
    'integrator', emptySignal), numel(files), 1);

for k = 1:numel(files)

    fprintf('\n========================================\n');
    fprintf('Lade %s\n', testNames(k));
    fprintf('========================================\n');

    loaded = load(files(k), 'meas');

    if ~isfield(loaded, 'meas')
        error('In %s wurde keine Variable "meas" gefunden.', files(k));
    end

    meas = loaded.meas;
    D(k).name = testNames(k);

    % Zeitbasis
    if isfield(meas, 'time')
        fallbackTime = meas.time;
    else
        fallbackTime = [];
    end

    % Verfügbare Felder ausgeben
    fprintf('\nVerfügbare Felder in meas:\n');
    disp(string(fieldnames(meas))');

    % Drehzahl
    D(k).omegaActual = readOptional(meas, "omega_e", fallbackTime);
    D(k).omegaDesired = readOptional(meas, "omega_e_desired", fallbackTime);

    % Throttle, Zuendwinkel und Integrator automatisch suchen
    throttleName = findSignalField(meas, candidates.throttle);
    ignitionName = findSignalField(meas, candidates.ignition);
    integratorName = findSignalField(meas, candidates.integrator);

    D(k).throttle = readOptional(meas, throttleName, fallbackTime);
    D(k).ignition = readOptional(meas, ignitionName, fallbackTime);
    D(k).integrator = readOptional(meas, integratorName, fallbackTime);

    % Erkannte Signale ausgeben
    fprintf('\nErkannte Signale:\n');
    fprintf('Throttle:   %s\n', char(D(k).throttle.name));
    fprintf('Zuendwinkel: %s\n', char(D(k).ignition.name));
    fprintf('Integrator:  %s\n', char(D(k).integrator.name));

end


%% 4. Messdaten als Tabellen in der Konsole ausgeben

maxConsoleRows = 100;

controllerTables = cell(2,1);

maxThrottleRate = nan(2,1);
meanThrottleRate = nan(2,1);
finalSpeedError = nan(2,1);

for k = 1:2

    fprintf('\n\n============================================\n');
    fprintf('MESSDATEN: %s\n', D(k).name);
    fprintf('============================================\n');

    % Zeitbasis der gemessenen Drehzahl verwenden
    t = D(k).omegaActual.t;

    % Falls keine Ist-Drehzahl vorhanden ist:
    if isempty(t)
        error('Keine Zeitbasis für %s gefunden.', D(k).name);
    end

    % Alle Signale auf dieselbe Zeitbasis bringen
    omegaActual = alignSignal(D(k).omegaActual, t);
    omegaDesired = alignSignal(D(k).omegaDesired, t);
    throttle = alignSignal(D(k).throttle, t);
    ignition = alignSignal(D(k).ignition, t);
    integrator = alignSignal(D(k).integrator, t);

    % Änderungsrate des Throttles aus Originalmessdaten berechnen
    throttleRate = nan(size(t));

    if ~isempty(D(k).throttle.y)

        tt = D(k).throttle.t;
        yy = D(k).throttle.y;

        dt = diff(tt);
        dy = diff(yy);

        valid = dt > 0 & isfinite(dt) & isfinite(dy);

        tMid = (tt(1:end-1) + tt(2:end))/2;
        rate = dy(valid) ./ dt(valid);

        rateSignal.t = tMid(valid);
        rateSignal.y = rate;

        throttleRate = alignSignal(rateSignal, t);

    end

    % Gesamte Tabelle erstellen
    T = table( ...
        t(:), ...
        omegaActual(:), ...
        omegaDesired(:), ...
        throttle(:), ...
        throttleRate(:), ...
        ignition(:), ...
        integrator(:), ...
        'VariableNames', { ...
        'time_s', ...
        'omega_actual', ...
        'omega_desired', ...
        'throttle', ...
        'throttle_rate', ...
        'ignition', ...
        'integrator'});

    controllerTables{k} = T;

    %% Tabelle in der Konsole anzeigen

    fprintf('\nAnzahl Messpunkte: %d\n', height(T));

    n = height(T);

    if n > maxConsoleRows
        idx = unique(round(linspace(1, n, maxConsoleRows)));
        Tdisplay = T(idx,:);
        fprintf('Zeige %d gleichmaessig verteilte Messpunkte.\n', ...
            height(Tdisplay));
    else
        Tdisplay = T;
    end

    format short g;
    disp(Tdisplay);

    %% Kennwerte berechnen

    validRate = abs(throttleRate(isfinite(throttleRate)));

    if ~isempty(validRate)
        maxThrottleRate(k) = max(validRate);
        meanThrottleRate(k) = mean(validRate);
    end

    validError = isfinite(omegaActual) & isfinite(omegaDesired);

    errorIndices = find(validError);

    if ~isempty(errorIndices)
        lastIdx = errorIndices(end);
        finalSpeedError(k) = ...
            omegaDesired(lastIdx) - omegaActual(lastIdx);
    end

    %% Vollständige Tabelle als CSV speichern

    csvFile = fullfile(results, ...
        char(D(k).name + "_Messdaten.csv"));

    writetable(T, csvFile);

    fprintf('\nVollstaendige Tabelle gespeichert:\n%s\n', csvFile);

end


%% 5. Zusammenfassung beider Controller

Summary = table( ...
    testNames(:), ...
    maxThrottleRate, ...
    meanThrottleRate, ...
    finalSpeedError, ...
    'VariableNames', { ...
    'Controller', ...
    'Max_Throttle_Rate', ...
    'Mean_Throttle_Rate', ...
    'Final_Speed_Error'});

fprintf('\n\n============================================\n');
fprintf('ZUSAMMENFASSUNG CONTROLLER 0013 / 0014\n');
fprintf('============================================\n');

disp(Summary);

%% 4. Vergleich plotten

C = lines(2);

hasIntegrator = any(arrayfun(@(x) ~isempty(x.integrator.y), D));

numberOfPlots = 4 + double(hasIntegrator);

fig = figure( ...
    'Name', 'Controllervergleich 0013 und 0014', ...
    'NumberTitle', 'off', ...
    'WindowStyle', 'normal');

layout = tiledlayout(fig, numberOfPlots, 1, ...
    'TileSpacing', 'compact', ...
    'Padding', 'compact');

%% Plot 1: Drehzahl

ax = nexttile(layout);
hold(ax, 'on');
grid(ax, 'on');
box(ax, 'on');

for k = 1:2

    if ~isempty(D(k).omegaActual.y)
        plot(ax, D(k).omegaActual.t, D(k).omegaActual.y, ...
            'Color', C(k,:), ...
            'LineWidth', 1.5, ...
            'DisplayName', sprintf('%s - Ist', D(k).name));
    end

    if ~isempty(D(k).omegaDesired.y)
        plot(ax, D(k).omegaDesired.t, D(k).omegaDesired.y, ...
            '--', ...
            'Color', C(k,:), ...
            'LineWidth', 1.2, ...
            'DisplayName', sprintf('%s - Soll', D(k).name));
    end

end

ylabel('Drehzahl [rad/s]');
title('Drehzahlvergleich');
legend(ax, 'Location', 'best');

%% Plot 2: Throttle

ax = nexttile(layout);
hold(ax, 'on');
grid(ax, 'on');
box(ax, 'on');

for k = 1:2

    if ~isempty(D(k).throttle.y)
        plot(ax, D(k).throttle.t, D(k).throttle.y, ...
            'Color', C(k,:), ...
            'LineWidth', 1.5, ...
            'DisplayName', sprintf('%s', D(k).name));
    end

end

ylabel('Throttle [Signal-Einheit]');
title('Throttle-Stellgröße');
legend(ax, 'Location', 'best');

%% Plot 3: Throttle-Aenderungsrate

ax = nexttile(layout);
hold(ax, 'on');
grid(ax, 'on');
box(ax, 'on');

for k = 1:2

    if ~isempty(D(k).throttle.y)

        t = D(k).throttle.t;
        y = D(k).throttle.y;

        dt = diff(t);
        dy = diff(y);

        valid = dt > 0 & isfinite(dt) & isfinite(dy);

        tRate = t(1:end-1) + dt/2;
        throttleRate = dy ./ dt;

        plot(ax, tRate(valid), throttleRate(valid), ...
            'Color', C(k,:), ...
            'LineWidth', 1.3, ...
            'DisplayName', D(k).name);

        if any(valid)
            maxRate = max(abs(throttleRate(valid)));

            fprintf('\n%s:\n', D(k).name);
            fprintf('Maximale |Throttle-Aenderungsrate|: %.4f [Einheit/s]\n', ...
                maxRate);
        end

    end

end

ylabel('d(Throttle)/dt [Einheit/s]');
title('Geschwindigkeit der Throttle-Verstellung');
legend(ax, 'Location', 'best');

%% Plot 4: Zuendwinkel

ax = nexttile(layout);
hold(ax, 'on');
grid(ax, 'on');
box(ax, 'on');

for k = 1:2

    if ~isempty(D(k).ignition.y)
        plot(ax, D(k).ignition.t, D(k).ignition.y, ...
            'Color', C(k,:), ...
            'LineWidth', 1.5, ...
            'DisplayName', D(k).name);
    end

end

ylabel('Zuendwinkel [Signal-Einheit]');
title('Zuendwinkelverlauf');
legend(ax, 'Location', 'best');

%% Plot 5: Integrator (falls vorhanden)

if hasIntegrator

    ax = nexttile(layout);
    hold(ax, 'on');
    grid(ax, 'on');
    box(ax, 'on');

    for k = 1:2

        if ~isempty(D(k).integrator.y)
            plot(ax, D(k).integrator.t, D(k).integrator.y, ...
                'Color', C(k,:), ...
                'LineWidth', 1.5, ...
                'DisplayName', D(k).name);
        end

    end

    ylabel('Integrator [Signal-Einheit]');
    title('Integratorverlauf');
    legend(ax, 'Location', 'best');

end

xlabel(layout, 'Zeit [s]');

%% 5. Grafik speichern

outputFile = fullfile(results, 'Controllervergleich_0013_0014.png');

try
    exportgraphics(fig, outputFile, 'Resolution', 200);
catch
    saveas(fig, outputFile);
end

fprintf('\nVergleich abgeschlossen.\n');
fprintf('Grafik gespeichert unter:\n%s\n', outputFile);


%% Hilfsfunktionen

function fieldName = findSignalField(meas, candidates)

    fieldName = "";
    fields = string(fieldnames(meas));

    % Zuerst nach exakten Feldnamen suchen
    for k = 1:numel(candidates)

        idx = find(strcmpi(fields, candidates(k)), 1);

        if ~isempty(idx)
            fieldName = fields(idx);
            return;
        end

    end

    % Danach nach enthaltenen Begriffen suchen
    for k = 1:numel(candidates)

        idx = find(contains(lower(fields), lower(candidates(k))), 1);

        if ~isempty(idx)
            fieldName = fields(idx);
            return;
        end

    end

end


function s = readOptional(meas, fieldName, fallbackTime)

    s = struct('t', [], 'y', [], 'name', string(fieldName));

    if strlength(string(fieldName)) == 0
        return;
    end

    if ~isfield(meas, char(fieldName))
        warning('Signal %s wurde nicht gefunden.', char(fieldName));
        return;
    end

    [s.t, s.y] = getSignal(meas.(char(fieldName)), fallbackTime);

end


function [t, y] = getSignal(signal, fallbackTime)

    if isstruct(signal) && isfield(signal, 'signals')

        y = signal.signals.values;

        if isfield(signal, 'time')
            t = signal.time;
        else
            t = fallbackTime;
        end

    elseif isa(signal, 'timeseries')

        t = signal.Time;
        y = signal.Data;

    else

        t = fallbackTime;
        y = signal;

    end

    y = squeeze(y);

    if ~isvector(y)
        y = y(:,1);
        warning('Mehrdimensionales Signal: Es wird nur der erste Kanal geplottet.');
    end

    y = y(:);

    if isempty(t)
        t = (0:numel(y)-1)';
        warning('Keine Zeitbasis gefunden. Es wird der Sampleindex verwendet.');
    else
        t = t(:);
    end

    if numel(t) ~= numel(y)
        error('Zeit- und Messdaten haben unterschiedliche Laengen!');
    end

end


function yq = alignSignal(signal, queryTime)

yq = nan(size(queryTime));

if isempty(signal.y) || isempty(signal.t)
    return;
end

x = double(signal.t(:));
y = double(signal.y(:));

% Ungueltige Messwerte entfernen
valid = isfinite(x) & isfinite(y);

x = x(valid);
y = y(valid);

if isempty(x)
    return;
end

% Doppelte Zeitpunkte entfernen
[x, ia] = unique(x, 'stable');
y = y(ia);

% Zeitpunkte sortieren
[x, order] = sort(x);
y = y(order);

if numel(x) == 1
    [distance, idx] = min(abs(queryTime - x));
    if distance < 1e-10
        yq(idx) = y;
    end
    return;
end

% Lineare Interpolation auf gemeinsame Zeitbasis
yq = interp1(x, y, queryTime, 'linear', NaN);

end

