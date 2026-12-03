
%% Drehzahlvergleich: 5 Dateien, 5 separate Plotfenster

%% 1. Ordner bestimmen
here = fileparts(mfilename('fullpath'));
tb = fileparts(here);
results = fullfile(tb, 'results3011');

%% 2. Dateien definieren
testNames = ["ctrltest_0010", "ctrltest_0011", ...
             "ctrltest_0012", "ctrltest_0013", ...
             "ctrltest_0014"];

files = fullfile(results, testNames + ".mat");

%% 3. Dateien überprüfen
if ~isfolder(results)
    error('Ordner nicht gefunden: %s', results);
end

for k = 1:numel(files)
    if ~isfile(files(k))
        error('Datei nicht gefunden: %s', files(k));
    end
end

%% 4. Fünf separate Figure-Fenster erstellen
figures = gobjects(numel(files), 1);

for k = 1:numel(files)

    fprintf('Erstelle Plot für %s ...\n', testNames(k));

    % Messdaten laden
    data = load(files(k), 'meas');
    meas = data.meas;

    % Ist-Drehzahl auslesen
    [t_actual, omega_actual] = getSignal(meas.omega_e, meas.time);

    % Soll-Drehzahl auslesen
    [t_desired, omega_desired] = getSignal(meas.omega_e_desired, meas.time);

    % Eigenständiges Fenster erzwingen
    figures(k) = figure( ...
        'Name', char(testNames(k)), ...
        'NumberTitle', 'off', ...
        'WindowStyle', 'normal', ...
        'Visible', 'on');

    hold on;
    grid on;
    box on;

    % Ist-Drehzahl
    plot(t_actual, omega_actual, ...
        'LineWidth', 1.5, ...
        'DisplayName', 'Ist-Drehzahl');

    % Soll-Drehzahl
    plot(t_desired, omega_desired, '--', ...
        'LineWidth', 1.5, ...
        'DisplayName', 'Soll-Drehzahl');

    % Formatierung
    xlabel('Zeit t [s]');
    ylabel('Winkelgeschwindigkeit [rad/s]');
    title(['Drehzahlvergleich - ' char(testNames(k))]);

    legend('Location', 'best');
    set(gca, 'FontSize', 12);

    hold off;

end

drawnow;

fprintf('\nAlle %d Diagramme wurden erstellt.\n', numel(files));


%% 5. Hilfsfunktion für die Messdaten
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

    t = t(:);
    y = y(:);

    if numel(t) ~= numel(y)
        error('Zeit- und Messdaten haben unterschiedliche Längen!');
    end

end
