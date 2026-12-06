%% rename_controllers.m  -  print the key numbers of controller files and rename the files after them
% New name: c12_du16_w120_th1121_ig1043_wc3p9_KI0p0025.mat ("." written as "p"), i.e. controller 12 with
%   du = nominal ignition retard [degCA, absolute value]   w  = nominal speed [rad/s]
%   th = throttle frequency, ig = ignition frequency [rad/s]  (controller alone, highest frequency with gain 1, normalized)
%   wc = total loop crossover [rad/s] (as freq_analysis)   KI = integral gain of the throttle

%% settings
folder            = '';      % '' = ask in a dialog
includeSubfolders = false;
doRename          = true;   % false = only print the table and write controller_overview.csv
doLoop            = true;    % false = skip wc (needs freq_analysis.m, slow)
Ts                = 1e-3;

%% paths and files
here  = fileparts(mfilename('fullpath'));
m3    = fileparts(here);
main0 = fileparts(m3);
addpath(here, m3, fullfile(m3,'_Models'), fullfile(main0,'M1 Model'), fullfile(main0,'M1 Model','models'), fullfile(main0,'M2 Identification'));
if isempty(folder), folder = uigetdir(m3, 'Folder with the controller files'); end
if isequal(folder, 0) || ~isfolder(folder), error('No valid folder selected.'); end
folder = char(folder);

if includeSubfolders, d = dir(fullfile(folder, '**', '*.mat')); else, d = dir(fullfile(folder, '*.mat')); end
need  = {'ISCS_Ad','ISCS_Bd','ISCS_Cd','ISCS_Dd','ISCS_Tu','ISCS_Ty'};
isCtl = arrayfun(@(f) all(ismember(need, who('-file', fullfile(f.folder, f.name)))), d);
d = d(isCtl);   nF = numel(d);
if nF == 0, error('No controller files in %s', folder); end
files = fullfile({d.folder}, {d.name});

%% numbers
w = logspace(-2, log10(0.999*pi/Ts), 20000);
[ign, spd, thrXo, ignXo, KIth, KIig] = deal(zeros(nF,1));   wc = nan(nF,1);   base = strings(nF,1);
for i = 1:nF
    c = load(files{i}, need{:});
    [~, b] = fileparts(d(i).name);
    base(i) = string(regexprep(b, '(_du\d+_w\d+_th[0-9NA]+_ig[0-9NA]+_wc[0-9pNA]+_KI[0-9pNA]+|_wc[0-9pNA]+_KI[0-9pNA]+_ign\d+_speed\d+)$', ''));
    ign(i) = abs(c.ISCS_Tu(2,2));   spd(i) = c.ISCS_Ty;
    Cz = ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Cd, c.ISCS_Dd, Ts);
    N  = squeeze(freqresp(Cz, w));
    thrXo(i) = highest0dB(N(1,:), w);   ignXo(i) = highest0dB(N(2,:), w);   % controller alone, normalized
    g0 = squeeze(freqresp(Cz, 1e-3));
    KIth(i) = abs(g0(1))*1e-3*abs(c.ISCS_Tu(1,1))/c.ISCS_Ty;
    KIig(i) = abs(g0(2))*1e-3*abs(c.ISCS_Tu(2,2))/c.ISCS_Ty;
end
if doLoop
    try
        evalc('R = freq_analysis(files, plots="none");');
        wc = arrayfun(@(r) r.wc, R(:));
    catch err
        warning('freq_analysis failed (%s): wc = NaN.', err.message);
    end
end

%% table
newName = strings(nF,1);
for i = 1:nF
    newName(i) = base(i) + sprintf('_du%d_w%d_th%s_ig%s_wc%s_KI%s.mat', round(ign(i)), round(spd(i)), num2txt(thrXo(i),0), num2txt(ignXo(i),0), num2txt(wc(i),1), num2txt(KIth(i),4));
end
T = table(base, ign, spd, wc, KIth, KIig, thrXo, ignXo, string({d.name})', string({d.folder})', newName, 'VariableNames', ...
    {'name','ign_nom','speed_nom','wc','KI_throttle','KI_ignition','thr_xo_alone','ign_xo_alone','old_file','folder','new_file'});
disp(T(:, 1:8));
writetable(T, fullfile(folder, 'controller_overview.csv'));

%% rename
if doRename
    for i = 1:height(T)
        if strcmp(T.old_file(i), T.new_file(i)), continue; end
        src = fullfile(T.folder(i), T.old_file(i));   dst = fullfile(T.folder(i), T.new_file(i));
        if isfile(dst), warning('%s exists, not renamed.', T.new_file(i)); continue; end
        movefile(src, dst);
        fprintf('%s  ->  %s\n', T.old_file(i), T.new_file(i));
    end
end

function s = num2txt(x, nd)
    if isnan(x), s = 'NA'; else, s = strrep(sprintf('%.*f', nd, x), '.', 'p'); end
end
function wx = highest0dB(g, w)
    i = find(abs(g) >= 1, 1, 'last');
    if isempty(i), wx = NaN; else, wx = w(i); end
end
