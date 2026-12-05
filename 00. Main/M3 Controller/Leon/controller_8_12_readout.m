
%% Vergleich Controller 8 und Controller 12
% Vollstaendiges Auslesen der Controller-Matrizen

clear;
clc;
close all;

format long g;

%% 1. Ordner bestimmen

here = fileparts(mfilename('fullpath'));
tb = fileparts(here);

results = fullfile(tb, 'TestBench_3011', 'results3011');

files = {
    fullfile(results, 'controller8.mat')
    fullfile(results, 'controller12.mat')
};

controllerNames = {
    'Controller 8 (Test 0013)'
    'Controller 12 (Test 0014)'
};

%% 2. Dateien ueberpruefen

for k = 1:2
    if ~isfile(files{k})
        error('Datei nicht gefunden: %s', files{k});
    end
end

%% 3. Konsolenausgabe in TXT-Datei speichern

reportFile = fullfile(results, 'Controller_Matrixvergleich.txt');

diary(reportFile);

fprintf('\n============================================\n');
fprintf('   CONTROLLER MATRIX VERGLEICH\n');
fprintf('============================================\n');

%% 4. Controller laden

C8 = load(files{1});
C12 = load(files{2});

controllers = {C8, C12};

%% 5. Verfuegbare Variablen anzeigen

for k = 1:2

    fprintf('\n\n============================================\n');
    fprintf('%s\n', controllerNames{k});
    fprintf('============================================\n');

    disp(fieldnames(controllers{k}));

end

%% 6. Matrizen vollstaendig ausgeben

matrixNames = {
    'ISCS_Ad'
    'ISCS_Bd'
    'ISCS_Cd'
    'ISCS_Dd'
    'ISCS_Tu'
    'ISCS_Ty'
};

for k = 1:2

    fprintf('\n\n############################################\n');
    fprintf('%s\n', controllerNames{k});
    fprintf('############################################\n');

    for j = 1:numel(matrixNames)

        name = matrixNames{j};

        if ~isfield(controllers{k}, name)
            warning('%s fehlt in %s.', name, controllerNames{k});
            continue;
        end

        M = controllers{k}.(name);

        fprintf('\n--------------------------------------------\n');
        fprintf('Matrix: %s\n', name);
        fprintf('Dimension: %s\n', mat2str(size(M)));
        fprintf('--------------------------------------------\n');

        disp(M);

    end

end

%% 7. Direkter Vergleich beider Controller

fprintf('\n\n============================================\n');
fprintf('       DIFFERENZ CONTROLLER 12 - 8\n');
fprintf('============================================\n');

parameter = strings(numel(matrixNames),1);
dimension = strings(numel(matrixNames),1);
maxDifference = zeros(numel(matrixNames),1);
frobeniusDifference = zeros(numel(matrixNames),1);
relativeDifference = zeros(numel(matrixNames),1);

for j = 1:numel(matrixNames)

    name = matrixNames{j};

    A = C8.(name);
    B = C12.(name);

    if ~isequal(size(A), size(B))
        warning('Unterschiedliche Dimensionen bei %s.', name);
        continue;
    end

    Delta = B - A;

    parameter(j) = name;
    dimension(j) = string(mat2str(size(A)));

    maxDifference(j) = max(abs(Delta(:)));

    frobeniusDifference(j) = norm(Delta, 'fro');

    relativeDifference(j) = ...
        100 * norm(Delta(:)) / max(norm(A(:)), eps);

    fprintf('\n--------------------------------------------\n');
    fprintf('Differenzmatrix: %s\n', name);
    fprintf('--------------------------------------------\n');

    disp(Delta);

end

%% 8. Zusammenfassung der Unterschiede

Summary = table( ...
    parameter, ...
    dimension, ...
    maxDifference, ...
    frobeniusDifference, ...
    relativeDifference, ...
    'VariableNames', { ...
    'Parameter', ...
    'Dimension', ...
    'Max_Abs_Difference', ...
    'Frobenius_Norm', ...
    'Relative_Difference_Percent'});

fprintf('\n\n============================================\n');
fprintf('             ZUSAMMENFASSUNG\n');
fprintf('============================================\n');

disp(Summary);

%% 9. Eigenwerte der A-Matrizen untersuchen

fprintf('\n\n============================================\n');
fprintf('       EIGENWERTE DER A-MATRIZEN\n');
fprintf('============================================\n');

poles8 = eig(C8.ISCS_Ad);
poles12 = eig(C12.ISCS_Ad);

fprintf('\nController 8:\n');
disp(poles8);

fprintf('Controller 12:\n');
disp(poles12);

fprintf('Spektralradius Controller 8: %.8f\n', ...
    max(abs(poles8)));

fprintf('Spektralradius Controller 12: %.8f\n', ...
    max(abs(poles12)));

%% 10. Vergleichstabelle speichern

writetable(Summary, ...
    fullfile(results, 'Controller_Matrixvergleich.csv'));

%% 11. Fertig

fprintf('\n\n============================================\n');
fprintf('Auswertung abgeschlossen.\n');
fprintf('============================================\n');

fprintf('\nTXT-Bericht:\n%s\n', reportFile);

fprintf('\nCSV-Vergleich:\n%s\n', ...
    fullfile(results, 'Controller_Matrixvergleich.csv'));

diary off;
