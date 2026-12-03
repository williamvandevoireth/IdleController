%% overview_controllers.m  -  Bode plots and one overview table of all controllers. Edit the settings, press Run.
% Figures: controller Bode C(z) and the six-panel comparison (|L|, Nyquist, |S|, |T|, |C S|) of freq_analysis.
% Table:   crossovers of the CONTROLLER alone (error -> throttle, error -> ignition; class 11 slide 6), total loop crossover,
%          mu, cost J and number of stalled test cases. Also written to overview_table.csv.
% SIMULATION ONLY. J and stalls come from the fast MATLAB copy of Bench_ISCS in lib/ (checked against Simulink with an
% instant load step: J within 0.1 % on controllers 1-4; the load ramp has NOT been checked in Simulink).
% The 17 stall cases are our own set (11 from robust_test.m plus 6 extra), not a course or TA test.

%% ---------------- settings ----------------
plotNames = ["9","2","8","12","3"];   % controllers in the figures (more than about 7 gets hard to read)
speed     = 100;                      % rad/s, operating point of the comparison figure
load_W    = 1200;                     % W
loadRamp  = true;                     % true: load ramp measured on our bench (with overshoot), false: instant step

%% ---------------- paths and files ----------------
here  = fileparts(mfilename('fullpath'));   tb = fileparts(here);   m3 = fileparts(tb);   main0 = fileparts(m3); here  = fileparts(mfilename('fullpath'));
tb    = fileparts(here);
m3    = fileparts(tb);
main0 = fileparts(m3);

% Ordner mit den Simulationsergebnissen
results = fullfile(tb, 'results_3011');
addpath(fullfile(here,'lib'), fullfile(m3,'_Testing'), m3, fullfile(m3,'_Models'), fullfile(main0,'M1 Model'), ...
        fullfile(main0,'M1 Model','models'), fullfile(main0,'M2 Identification'));
rel = [compose("controller%d.mat",1:8), fullfile("Low_crossover_frequency", compose("controller%d.mat",9:13)), ...
       fullfile("Separated_throttle_ignition", compose("controller%d.mat",14:15))];
rel = rel(arrayfun(@(r) isfile(fullfile(tb,r)), rel));
files = cellstr(fullfile(tb, rel));
names = erase(string(regexp(files,'controller\d+(?=\.mat$)','match','once')), "controller");
nF = numel(files);

%% ---------------- figures ----------------
[~, ip] = ismember(plotNames, names);
freq_analysis(files(ip(ip>0)), plots=["controller","compare"], speed=speed, load=load_W);

%% ---------------- frequency numbers ----------------
need = {'ISCS_Ad','ISCS_Bd','ISCS_Cd','ISCS_Dd','ISCS_Tu','ISCS_Ty'};
clear C
for i = 1:nF, C(i) = load(files{i}, need{:}); end %#ok<SAGROW>
w = logspace(-4, log10(3000), 20000);
X = zeros(nF,4);                                    % [th norm, ign norm, th phys, ign phys]
for i = 1:nF
    Nz = squeeze(freqresp(ss(C(i).ISCS_Ad,C(i).ISCS_Bd,C(i).ISCS_Cd,C(i).ISCS_Dd,1e-3), w));
    Ph = diag(C(i).ISCS_Tu).*Nz/C(i).ISCS_Ty;
    X(i,:) = [highest0dB(Nz(1,:),w), highest0dB(Nz(2,:),w), highest0dB(Ph(1,:),w), highest0dB(Ph(2,:),w)];
end
evalc('R = freq_analysis(files, plots="none");');
wcTot = arrayfun(@(r) max([r.cases.wc]), R).';
mu    = arrayfun(@(r) min([r.cases.mu]), R).';
stab  = arrayfun(@(r) all([r.cases.stable]), R).';

%% ---------------- cost and stalls ----------------
[E, mk] = bench_env(main0);
[S, caseNames, grp] = stress_set(E, mk, 90);        % 17 cases, ignition limit -30 degCA
Sp = [];
for s = 1:5, Sp = [Sp, comp_scen(E,mk,s,1,0,-30,E.ident,0,0,90,1200)]; end %#ok<AGROW>
[S.ramp] = deal(loadRamp);   [Sp.ramp] = deal(loadRamp);
Wm = evalset(C, S, grp, E, 200);                    % lowest speed per controller and case
[~, J] = evalset(C, Sp, 1:5, E, 200);
Wp = evalset(C, Sp, 1:5, E, 200);                   % lowest speed on the five J profiles
stalls   = sum(Wm < 50, 2);
Jmean    = mean(J, 2);
stallsJ  = sum(Wp < 50, 2);

%% ---------------- table ----------------
T = table(names(:), round(X(:,1),3,'significant'), round(X(:,2),3,'significant'), round(X(:,3),3,'significant'), ...
          round(X(:,4),3,'significant'), round(wcTot,2), round(mu,2), stab, round(Jmean), stallsJ, stalls, ...
    'VariableNames', {'controller','th_norm','ign_norm','th_phys','ign_phys','total_wc_max','mu_min','stable', ...
                      'J_mean','stalled_J_profiles_of5','stalled_cases_of17'});
fprintf('\nCrossovers in rad/s: highest 0 dB crossing of |C| (targets, slide 6: throttle 1-10, ignition 100-1000)\n');
fprintf('J: mean of 5 random profiles (references >= 90 rad/s). A J with a stall on those profiles is NOT comparable.\n');
fprintf('Load: %s. Stall = speed below 50 rad/s.\n\n', string(ifelse(loadRamp,'measured ramp','instant step')));
disp(T)
writetable(T, fullfile(here,'overview_table.csv'));

fig = uifigure('Name','Controller overview', 'Position',[80 200 1250 460]);
D = table2cell(T);   D(:,1) = cellstr(names(:));
uitable(fig, 'Position',[10 10 1230 440], 'Data',D, 'ColumnName', {'controller','throttle wc norm','ignition wc norm', ...
        'throttle wc phys','ignition wc phys','total loop wc max','min mu','stable','J mean', ...
        'stalls on J profiles (of 5)','stalled test cases (of 17)'});

%% ---------------- local functions ----------------
function x = highest0dB(c, w)
% highest frequency at which |c| crosses 0 dB; above 2900 rad/s is ignored (Tustin zero). NaN = never crosses
j = find(diff(sign(abs(c) - 1)) ~= 0 & w(1:end-1) < 2900, 1, 'last');
if isempty(j), x = NaN; else, x = w(j); end
end
function s = ifelse(c, a, b)
if c, s = a; else, s = b; end
end
