%% LQGI_optimize_practical_v3.m
% Robust multi-start tuning of the existing LQGI controller (practical v3).
%
% Important fixes compared with v2:
%   1) The exact known-good template controller is ALWAYS included in final
%      validation, even when its screening score is not among the top few.
%   2) If no candidate passes every hard constraint, the best VALIDATED
%      candidate is still saved as controller1.mat and is explicitly marked
%      BEST_EFFORT_NOT_FEASIBLE. The previous controller is backed up first.
%   3) Candidate ranking for the no-feasible case uses a finite, normalized
%      violation score. Unstable candidates no longer all collapse to Inf
%      and become impossible to compare meaningfully.
%   4) Validation is selected using the validation seeds, not a near-feasible
%      candidate taken from the screening seeds only.
%   5) rho is kept around the working value 1. The rho=0 design is avoided.
%   6) The official competition J is the main performance objective; its
%      throttle-activity term is NOT double-counted.
%   7) Nyquist return-distance and peak throttle slew are diagnostics /
%      tie-breakers, NOT artificial hard constraints. Exact closed-loop pole
%      stability is checked in continuous and sampled-data models.
%   8) Best-effort ranking is lexicographic: stability, stall margin,
%      crossover violation, return-distance, throttle slew, then competition J.
%      A candidate that meets the 50 rad/s stall limit is never ranked below
%      one that violates it merely because the latter has a smaller peak slew.
%
% Peak slew is measured for a 10 rad/s reference step in the linear
% sampled-data loop. It is diagnostic only; the competition J already
% penalizes the integrated throttle activity.
%
% Run from M3 Controller/<Name>/.

clearvars -except ans

%% ------------------------------------------------------------------------
% PROJECT PATHS AND PROJECT INITIALIZATION
% -------------------------------------------------------------------------
pd = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), ...
    {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models')];
addpath(strjoin(pd(isfolder(pd)),pathsep));

main  % Project initialization (project template)

myDir = fileparts(mfilename('fullpath'));
[~,myName] = fileparts(myDir);

%% ------------------------------------------------------------------------
% FIXED DESIGN PARAMETERS
% -------------------------------------------------------------------------
S = load('LinModels_bench.mat');
M = S.M;

w_design = 100;       % Design point inside competition speed range [rad/s]
du_nom  = -15;       % Nominal ignition retard [degCA]
P_design = 1800;      % Match the supplied LQGI_run_Template [W]
K1       = 5;         % Match the supplied LQGI_run_Template integrator scaling
Ts       = 1e-3;
loadOn   = 1200;      % Load-on level used in linear robustness checks [W]
kZeta    = 2.3345e-4; % Fuel-efficiency coefficient [1/(degCA)^2]
controllerNumber = 1; % Set to 2 to create controller2.mat

k = find([M.delta_u_nom] == du_nom & ...
         abs([M.omega_e_nom] - w_design) < 1,1);
if isempty(k)
    error('No linear model at %g rad/s and delta_u_nom %g.',w_design,du_nom);
end
Lm = M(k);

modelIndicesForRange = find([M.delta_u_nom] == du_nom);
modelSpeeds = [M(modelIndicesForRange).omega_e_nom];
if isempty(modelSpeeds)
    error('No linear models are available for delta_u_nom = %.4g.',du_nom);
end
fprintf('Available linear-model speed coverage at this ignition: %.1f ... %.1f rad/s\n', ...
    min(modelSpeeds),max(modelSpeeds));
if min(modelSpeeds) > 70 || max(modelSpeeds) < 200
    warning(['The available linear models do not cover the full competition ', ...
        'range of 70...200 rad/s. Robustness claims outside the available ', ...
        'model range cannot be made.']);
end

%% ------------------------------------------------------------------------
% SEARCH SETTINGS
% -------------------------------------------------------------------------
% Parameter vector p = [rho, r1, r2, qw, qobs, K1].
% Keep rho around 1 and include K1 in the search because it shapes the
% throttle integrator path and the crossover/actuation trade-off.
p0 = [1, 3, 1, 100, 1e-4, 5];

% Focused bounds around the working template. Avoid rho=0 because it
% removes the direct throttle feedback path and caused stall-floor results.
pMin = [0.85, 0.5, 0.20, 30, 2e-5, 1.0];
pMax = [1.15, 40, 4.0, 400, 4e-4, 10.0];

% Reproducible screening and multi-seed final validation.
searchSeeds     = [1 2 3];
validationSeeds = 1:5;

% Multi-start search size and local refinement.
rng(17,'twister');
Nrandom       = 16;
nLocalStarts  = 4;
localRounds   = 1;
rhoStep       = 0.025;
logStep       = log10([1.5 1.5 1.6 1.8 1.5]);
nFinalists    = 10;

% Actual hard competition/design requirements.
wcLimit     = 5.0;     % Maximum crossover [rad/s], strict inequality
wcTarget    = 4.25;    % Preferred soft target below the hard limit
stallLimit  = 50.0;    % Worst nonlinear minimum speed must be >= 50 rad/s
muReference = 0.50;    % Preferred return-distance reference (diagnostic only)

% Classical margins are diagnostics, not hard constraints for this plant.
% The open-loop plant can be unstable at low speed with load ON, and multiple
% crossings can make scalar PM/GM thresholds overly restrictive.
pmDiagnosticTarget = 30.0;
gmDiagnosticTarget_dB = 6.0;

% Peak-slew measurement: diagnostic only (not a hard actuator limit).
% The competition's integrated throttle activity is already contained in J.
rateTestStepRadS  = 10.0;  % reference step used for the linear rate test [rad/s]
rateTestDuration  = 5.0;   % linear rate-test duration [s]

% Soft penalty only for crossover exceeding the preferred target.
% Peak slew is used as a tie-breaker, not as a made-up hard constraint.
wCrossover  = 35.0;

% Frequency grids for Nyquist-distance checks.
% Continuous analysis covers a broad range. Discrete analysis stops below
% the Nyquist frequency pi/Ts.
wRobustC = logspace(-4,4,8000);
wRobustD = logspace(-4,log10(0.999*pi/Ts),8000);

% Output files.
cfg.tempFile = fullfile(myDir,'controller_OPT_TEMP.mat');
cfg.bestFile = fullfile(myDir,sprintf('controller%d.mat',controllerNumber));
cfg.resultsFile = fullfile(myDir, ...
    sprintf('optimization_results_%s.mat',myName));

% Pass settings to local functions.
cfg.M = M;
cfg.S = S;
cfg.Lm = Lm;
cfg.du_nom = du_nom;
cfg.P_design = P_design;
cfg.Ts = Ts;
cfg.loadOn = loadOn;
cfg.kZeta = kZeta;
cfg.wRobustC = wRobustC;
cfg.wRobustD = wRobustD;
cfg.wcLimit = wcLimit;
cfg.muReference = muReference;
cfg.stallLimit = stallLimit;
cfg.wcTarget = wcTarget;
cfg.pmDiagnosticTarget = pmDiagnosticTarget;
cfg.gmDiagnosticTarget_dB = gmDiagnosticTarget_dB;
cfg.rateTestStepRadS = rateTestStepRadS;
cfg.rateTestDuration = rateTestDuration;
cfg.wCrossover = wCrossover;
cfg.searchSeeds = searchSeeds;

%% ------------------------------------------------------------------------
% BUILD AN INITIAL SET OF CANDIDATES
% -------------------------------------------------------------------------
fprintf('\n============================================================\n');
fprintf(' LQGI MULTI-START OPTIMIZATION\n');
fprintf('============================================================\n');
kmaxNom = 1/(1-kZeta*du_nom^2);
if ~isfinite(kmaxNom) || (1-kZeta*du_nom^2) <= 0
    error('Invalid delta_u_nom: 1-kZeta*delta_u_nom^2 must be positive.');
end
trackingWeightNom = 0.2*kmaxNom^2.5;
fprintf('Design point: %.1f rad/s | load: %.0f W | ignition: %.0f degCA\n', ...
    w_design,P_design,du_nom);
fprintf('Competition cost coefficient: kmax=%.6f, 0.2*kmax^2.5=%.6f\n', ...
    kmaxNom,trackingWeightNom);
fprintf('Load switching checked as 0 / %.0f W; Ts=%.4g s\n',loadOn,Ts);
fprintf('Competition output file: %s\n',cfg.bestFile);
fprintf('Search seeds: %s | validation seeds: %s\n', ...
    mat2str(searchSeeds),mat2str(validationSeeds));
fprintf('HARD LIMIT: maximum crossover < %.2f rad/s (soft target %.2f)\n',wcLimit,wcTarget);
fprintf('HARD LIMIT: nonlinear minimum speed >= %.1f rad/s\n',stallLimit);
fprintf('Nyquist return-distance is reported as a robustness diagnostic; no arbitrary 0.50 hard gate.\n');
fprintf('PM/GM are diagnostics (targets %.1f deg / %.1f dB), not hard gates.\n', ...
    pmDiagnosticTarget,gmDiagnosticTarget_dB);
fprintf('Peak throttle slew is diagnostic only (%.1f rad/s reference-step test).\n',rateTestStepRadS);
fprintf('Throttle activity is already included in the official competition cost J.\n');
fprintf('rho search is centred at 1.0 to preserve the working template throttle path.\n');
fprintf('Continuous and sampled-data linear loops are both checked.\n');

% Structured rho/r1 sweep centred around the known-good baseline.
% Avoid the aggressive r1=20-only finalist set that dominated the previous
% run. Include values below and above the baseline r1=3.
rhoGrid = [0.90 1.00 1.10];
r1Grid  = [1.5 3 5 8 12 20 30 40];
[rhoMat,r1Mat] = ndgrid(rhoGrid,r1Grid);
Pscan = [rhoMat(:), r1Mat(:), repmat(p0(3:6),numel(rhoMat),1)];

% Focused variants around the template. The baseline row is deliberately
% retained and will also be forced into final validation.
Pmanual = [ ...
    1.00, 3.0, 1.0, 100, 1.0e-4, 5.0; ... % exact known-good baseline
    1.00, 1.5, 1.0, 100, 1.0e-4, 5.0; ...
    1.00, 5.0, 1.0, 100, 1.0e-4, 5.0; ...
    1.00, 8.0, 1.0, 100, 1.0e-4, 5.0; ...
    1.00, 3.0, 0.7, 100, 1.0e-4, 5.0; ...
    1.00, 3.0, 1.5, 100, 1.0e-4, 5.0; ...
    1.00, 5.0, 1.0, 150, 1.0e-4, 5.0; ...
    1.00, 3.0, 1.0, 150, 2.0e-4, 5.0; ...
    0.95, 3.0, 1.0, 100, 1.0e-4, 5.0; ...
    1.05, 3.0, 1.0, 100, 1.0e-4, 5.0; ...
    1.00, 5.0, 1.5, 150, 1.5e-4, 5.0; ...
    1.00, 2.0, 1.0,  75, 7.5e-5, 5.0; ...
    1.00, 3.0, 1.0, 100, 1.0e-4, 1.0; ... % sweep integrator scaling K1
    1.00, 3.0, 1.0, 100, 1.0e-4, 2.0; ...
    1.00, 3.0, 1.0, 100, 1.0e-4, 8.0; ...
    1.00, 3.0, 1.0, 100, 1.0e-4,10.0; ...
    1.025,30.0,1.5,100,1.0e-4,5.0; ... % observed candidate with min speed > 50
    0.93463,19.104,0.73099,37.132,1.0235e-4,5.0]; % previous best-cost candidate

% Random log-uniform sampling within the focused bounds. rho is sampled
% around one, never near zero.
Prandom = zeros(Nrandom,6);
for ii = 1:Nrandom
    Prandom(ii,1) = pMin(1) + rand*(pMax(1)-pMin(1));
    for jj = 2:6
        lo = log10(pMin(jj));
        hi = log10(pMax(jj));
        Prandom(ii,jj) = 10^(lo + rand*(hi-lo));
    end
end

Pinitial = [p0; Pscan; Pmanual; Prandom];
Pinitial = clampCandidates(Pinitial,pMin,pMax);
Pinitial = unique(Pinitial,'rows','stable');

allP = zeros(0,6);
allM = repmat(emptyMetrics(),0,1);

fprintf('\nInitial candidate batch: %d parameter sets\n',size(Pinitial,1));
for ii = 1:size(Pinitial,1)
    p = Pinitial(ii,:);
    fprintf('\n[Initial %d/%d] ',ii,size(Pinitial,1));
    printParameters(p);
    m = evaluateCandidate(p,cfg,searchSeeds);
    allP(end+1,:) = p; %#ok<SAGROW>
    allM(end+1,1) = m; %#ok<SAGROW>
    printMetrics(m,cfg);
end

%% ------------------------------------------------------------------------
% LOCAL REFINEMENT AROUND MULTIPLE GOOD STARTING POINTS
% -------------------------------------------------------------------------
ranks = arrayfun(@(mm) candidateRank(mm,cfg),allM);
[~,order] = sort(ranks,'ascend');
startCount = min(nLocalStarts,numel(order));
startIndices = order(1:startCount);

fprintf('\n============================================================\n');
fprintf(' LOCAL REFINEMENT AROUND %d STARTING POINT(S)\n',startCount);
fprintf('============================================================\n');

for ss = 1:startCount
    centerP = allP(startIndices(ss),:);
    centerM = allM(startIndices(ss));
    fprintf('\nRefinement start %d: ',ss);
    printParameters(centerP);

    for rr = 1:localRounds
        for parameterIndex = 1:6
            baseP = centerP;
            localP = centerP;
            localM = centerM;
            for direction = [-1 1]
                trialP = baseP;
                if parameterIndex == 1
                    trialP(1) = baseP(1) + direction*rhoStep;
                else
                    trialP(parameterIndex) = 10^( ...
                        log10(baseP(parameterIndex)) + ...
                        direction*logStep(parameterIndex-1));
                end
                trialP = min(max(trialP,pMin),pMax);

                if isDuplicate(trialP,allP)
                    continue;
                end

                fprintf('\n[Local start %d, round %d] ',ss,rr);
                printParameters(trialP);
                trialM = evaluateCandidate(trialP,cfg,searchSeeds);
                allP(end+1,:) = trialP; %#ok<SAGROW>
                allM(end+1,1) = trialM; %#ok<SAGROW>
                printMetrics(trialM,cfg);

                if candidateRank(trialM,cfg) < candidateRank(localM,cfg)
                    localP = trialP;
                    localM = trialM;
                end
            end
            centerP = localP;
            centerM = localM;
        end
    end
end

%% ------------------------------------------------------------------------
% FINAL VALIDATION AND BEST-EFFORT SELECTION
% -------------------------------------------------------------------------
% Always validate the original baseline, even if it is not among the top
% screening candidates. Also force in the best official-J candidate so the
% final comparison does not depend solely on the custom ranking.
[~,baselineIdx] = min(sum(abs(allP - p0),2));
% Force the previously observed stall-safe candidate into final validation.
pSafety = [1.025,30.0,1.5,100,1.0e-4,5.0];
[~,safetyIdx] = min(sum(abs(allP - pSafety),2));
[~,rankOrder] = sort(arrayfun(@(mm) candidateRank(mm,cfg),allM),'ascend');
finalistIndices = rankOrder(1:min(nFinalists,numel(rankOrder)));
finalistIndices(end+1,1) = safetyIdx; %#ok<SAGROW>
validScreen = find([allM.valid] & isfinite([allM.J]));
if ~isempty(validScreen)
    [~,jloc] = min([allM(validScreen).J]);
    finalistIndices(end+1,1) = validScreen(jloc); %#ok<SAGROW>
end
finalistIndices(end+1,1) = baselineIdx; %#ok<SAGROW>
finalistIndices = unique(finalistIndices,'stable');

fprintf('\n============================================================\n');
fprintf(' FINAL VALIDATION ON SEEDS %s\n',mat2str(validationSeeds));
fprintf(' Baseline and previous stall-safe candidate are forcibly included in validation.\n');
fprintf('============================================================\n');

finalP = zeros(0,6);
finalM = repmat(emptyMetrics(),0,1);
for ii = 1:numel(finalistIndices)
    p = allP(finalistIndices(ii),:);
    fprintf('\n[Validation %d/%d] ',ii,numel(finalistIndices));
    printParameters(p);
    m = evaluateCandidate(p,cfg,validationSeeds);
    finalP(end+1,:) = p; %#ok<SAGROW>
    finalM(end+1,1) = m; %#ok<SAGROW>
    printMetrics(m,cfg);
end

% Select from VALIDATION results. If no finalist is fully feasible, select
% the best validated near-feasible candidate instead of throwing an error.
validFinal = find([finalM.valid] & isfinite([finalM.J]));
if isempty(validFinal)
    warning(['None of the finalists completed a valid nonlinear validation. ', ...
        'Falling back to the exact template baseline; it will be saved as ', ...
        'UNVALIDATED_BASELINE_FALLBACK.']);
    bestP = p0;
    bestM = emptyMetrics();
    selectedStatus = 'UNVALIDATED_BASELINE_FALLBACK';
else
    finalRanks = arrayfun(@(mm) candidateRank(mm,cfg),finalM);
    [~,localBest] = min(finalRanks(validFinal));
    bestIdx = validFinal(localBest);
    bestP = finalP(bestIdx,:);
    bestM = finalM(bestIdx);
    if bestM.feasible
        selectedStatus = 'VALIDATED_FEASIBLE';
    else
        selectedStatus = 'BEST_EFFORT_NOT_FEASIBLE';
    end
end

% Preserve the previous controller before writing the new best-effort file.
if isfile(cfg.bestFile)
    [~,baseName,ext] = fileparts(cfg.bestFile);
    backupFile = fullfile(myDir, ...
        sprintf('%s_backup_%s%s',baseName,datestr(now,'yyyymmdd_HHMMSS'),ext));
    [ok,msg] = copyfile(cfg.bestFile,backupFile);
    if ok
        fprintf('Previous controller backed up to: %s\n',backupFile);
    else
        warning('Could not back up existing controller: %s',msg);
    end
else
    backupFile = '';
end

% Save the selected candidate whether feasible or not. The status is stored
% in the results MAT-file and printed clearly; the competition file itself
% contains only the required controller matrices.
K1 = bestP(6); % Report/save the selected integrator scaling.
bestController = buildController(bestP,cfg);
saveCompetitionFile(cfg.bestFile,bestController);

Results = metricsToTable(allP,allM);
ValidationResults = metricsToTable(finalP,finalM);
FeasibleResults = Results(Results.Feasible == 1,:);
if ~isempty(FeasibleResults)
    TopByCrossover = sortrows(FeasibleResults, ...
        {'WcMax','DesignScore'},{'ascend','ascend'});
    TopByScore = sortrows(FeasibleResults, ...
        {'DesignScore','WcMax'},{'ascend','ascend'});
else
    TopByCrossover = FeasibleResults;
    TopByScore = FeasibleResults;
end

fprintf('\n\n============================================================\n');
fprintf(' OPTIMIZATION FINISHED: %s\n',selectedStatus);
fprintf('============================================================\n');
fprintf('Selected parameters:\n');
printParameters(bestP);
if bestM.valid
    fprintf('Validation mean J      = %.2f (std %.2f)\n',bestM.J,bestM.Jstd);
    fprintf('Mean tracking cost     = %.2f\n',bestM.tracking);
    fprintf('Mean throttle activity = %.2f\n',bestM.throttle);
    fprintf('Worst minimum speed    = %.2f rad/s\n',bestM.minSpeed);
    fprintf('Mean RMS error         = %.2f rad/s\n',bestM.rms);
    fprintf('Worst min|1+L|         = %.4f (diagnostic; larger is more robust)\n',bestM.muMin);
    fprintf('Worst crossover       = %.4f rad/s (requirement < %.2f)\n',bestM.wcMax,wcLimit);
    fprintf('Peak throttle slew    = %.4g %%/s (diagnostic only)\n', ...
        bestM.peakThrottleRate);
    fprintf('All linear loops stable = %d\n',bestM.allStable);
    fprintf('All hard constraints    = %d\n',bestM.feasible);
else
    fprintf('No candidate completed validation successfully.\n');
end

if strcmp(selectedStatus,'VALIDATED_FEASIBLE')
    fprintf('\n*** Selected controller passed all defined hard constraints. ***\n');
elseif strcmp(selectedStatus,'BEST_EFFORT_NOT_FEASIBLE')
    fprintf(['\nWARNING: No fully feasible candidate was found. The best validated ', ...
        'candidate has nevertheless been saved. Do NOT treat it as having ', ...
        'passed the hard constraints.\n']);
else
    fprintf(['\nWARNING: Only the template baseline could be saved; its new ', ...
        'validation did not complete successfully.\n']);
end
fprintf('Controller file: %s\n',cfg.bestFile);
if ~isempty(backupFile)
    fprintf('Previous controller backup: %s\n',backupFile);
end

fprintf('\nFINAL VALIDATION TABLE:\n');
disp(ValidationResults);
if ~isempty(FeasibleResults)
    fprintf('\nTOP FEASIBLE CANDIDATES BY DESIGN SCORE:\n');
    disp(TopByScore(1:min(10,height(TopByScore)),:));
else
    fprintf('\nNo fully feasible screening candidate was found.\n');
end

% Recompute and store detailed per-operating-point diagnostics for the
% selected controller, including continuous and sampled-data Nyquist data.
RobustnessDetails = table();
try
    [~,~,~,~,~,~,RobustnessDetails] = ...
        robustnessMetrics(bestController.sysc,bestController,cfg);
    fprintf('\nSELECTED CONTROLLER ROBUSTNESS DETAILS:\n');
    disp(RobustnessDetails);
    plotWorstCaseNyquist(RobustnessDetails,bestController,cfg);
catch ME
    warning('Could not produce final detailed robustness report: %s',ME.message);
end

save(cfg.resultsFile,'allP','allM','Results','TopByCrossover','TopByScore', ...
    'finalP','finalM','ValidationResults','bestP','bestM','selectedStatus', ...
    'RobustnessDetails','backupFile','w_design','du_nom','P_design','K1','Ts','pMin','pMax', ...
    'searchSeeds','validationSeeds','muReference','stallLimit','wcLimit','wcTarget', ...
    'pmDiagnosticTarget','gmDiagnosticTarget_dB', ...
    'rateTestStepRadS','rateTestDuration','wCrossover');
fprintf('Optimization results saved to: %s\n',cfg.resultsFile);

%% ========================================================================
% LOCAL FUNCTIONS
% ========================================================================

function m = evaluateCandidate(p,cfg,seeds)
    m = emptyMetrics();
    try
        c = buildController(p,cfg);

        [muMin,wcMax,allStable,pmMin,gmMin_dB,peakThrottleRate] = ...
            robustnessMetrics(c.sysc,c,cfg);

        saveCompetitionFile(cfg.tempFile,c);

        n = numel(seeds);
        Jv = nan(1,n);
        Jtrackv = nan(1,n);
        Jthrottlev = nan(1,n);
        minSpeedv = nan(1,n);
        rmsv = nan(1,n);

        for ii = 1:n
            txt = runCompetitionTest(cfg.tempFile,seeds(ii));
            [Jv(ii),Jtrackv(ii),Jthrottlev(ii),minSpeedv(ii),rmsv(ii)] = ...
                parseCompetitionOutput(txt);
        end

        m.J = mean(Jv);
        m.Jstd = std(Jv,0);
        m.tracking = mean(Jtrackv);
        m.throttle = mean(Jthrottlev);
        m.minSpeed = min(minSpeedv);  % Worst seed, not average
        m.rms = mean(rmsv);
        m.muMin = muMin;
        m.wcMax = wcMax;
        m.pmMin = pmMin;
        m.gmMin_dB = gmMin_dB;
        m.peakThrottleRate = peakThrottleRate;
        m.allStable = allStable;
        m.seedJ = Jv;
        m.seedMinSpeed = minSpeedv;

        % Hard requirements are only those explicitly requested:
        %   - all continuous and sampled-data closed loops stable
        %   - every nonlinear validation seed remains at/above stall limit
        %   - worst crossover is strictly below 5 rad/s
        % The return-difference distance and peak step slew remain useful
        % robustness/dynamic diagnostics, but are NOT hard gates.
        m.meetsWc = isfinite(wcMax) && wcMax < cfg.wcLimit;
        m.meetsRate = isfinite(peakThrottleRate); % diagnostic: finite response
        simulationOK = all(isfinite([Jv Jtrackv Jthrottlev minSpeedv rmsv]));
        m.feasible = allStable && m.meetsWc && ...
            m.minSpeed >= cfg.stallLimit && simulationOK;

        % Official J already includes the integral throttle activity.
        % Do not double-count it. Add only a soft penalty when the maximum
        % crossover exceeds the preferred target; peak slew is a tie-breaker.
        wcExcess = max(0,m.wcMax-cfg.wcTarget);
        if ~isfinite(wcExcess), wcExcess = 100; end
        m.score = m.J + cfg.wCrossover*wcExcess^2;

        m.valid = true;
    catch ME
        m.valid = false;
        m.feasible = false;
        m.meetsWc = false;
        m.meetsRate = false;
        m.error = ME.message;
        m.score = inf;
    end
end

function c = buildController(p,cfg)
    rho = p(1);
    r1 = p(2);
    r2 = p(3);
    qw = p(4);
    qobs = p(5);
    K1 = p(6);

    Lm = cfg.Lm;
    Aplant = Lm.A;
    Bplant = Lm.B;
    Cplant = Lm.C;
    Dplant = Lm.D;

    iw = find(abs(Cplant) > 0.5,1);
    if isempty(iw)
        error('Could not identify engine-speed state in design model.');
    end

    kl = @(P,w0) P/(w0^2*cfg.S.eta_gen*cfg.S.Theta_e);
    Aplant(iw,iw) = Aplant(iw,iw) + kl(cfg.P_design,Lm.omega_e_nom);

    % No balancing: use original state coordinates throughout.
    Ab = Aplant;
    Bb = Bplant;
    Cb = Cplant;
    Ds = Dplant;

    if norm(Ds,'fro') > 1e-12
        error('D is not zero; this LQGI augmentation assumes D = 0.');
    end

    % LQGI extension from the supplied template. Keep rho near 1 so the
    % direct throttle feedback path remains present. The R(1,1)=r1 penalty
    % shapes the throttle-related augmented control action; actual throttle
    % slew is separately measured on the sampled-data closed loop.
    Ae = 0;
    Be = [1 0];
    Ce = [K1; 0];
    De = diag([rho 1]);

    n = size(Ab,1);
    Aaug = [Ab, Bb*Ce; zeros(1,n), Ae];
    Baug = [Bb*De; Be];
    Caug = [Cb, Ds*Ce];

    Q = qw*(Caug'*Caug);
    R = diag([r1 r2]);
    K = lqr(Aaug,Baug,Q,R);
    Lg = lqr(Aaug',Caug',Baug*Baug',qobs)';

    nx = size(Aaug,1);
    Dc = zeros(2,1);
    ISCS_Ac = [Ae, -Be*K; zeros(nx,1), Aaug-Baug*K-Lg*Caug];
    ISCS_Bc = [Be*Dc; -Lg];
    ISCS_Cc = [Ce, -De*K];
    ISCS_Dc = De*Dc;

    sysc = ss(ISCS_Ac,ISCS_Bc,ISCS_Cc,ISCS_Dc);
    sysc.TimeUnit = 'seconds';
    sysd = c2d(sysc,cfg.Ts,'tustin');

    c.ISCS_Ad = sysd.A;
    c.ISCS_Bd = sysd.B;
    c.ISCS_Cd = sysd.C;
    c.ISCS_Dd = sysd.D;
    c.ISCS_Tu = diag([Lm.u_alpha_nom,Lm.delta_u_nom]);
    c.ISCS_Ty = Lm.omega_e_nom;
    c.Obs_Cy = Caug;
    c.sysc = sysc;
    c.sysd = sysd;

    % Check the required competition matrix dimensions immediately.
    expected = {[12 12],[12 1],[2 12],[2 1]};
    actual = {size(c.ISCS_Ad),size(c.ISCS_Bd), ...
              size(c.ISCS_Cd),size(c.ISCS_Dd)};
    names = {'ISCS_Ad','ISCS_Bd','ISCS_Cd','ISCS_Dd'};
    for kk = 1:numel(names)
        if ~isequal(actual{kk},expected{kk})
            error('%s has size %s; competition requires %s.', ...
                names{kk},mat2str(actual{kk}),mat2str(expected{kk}));
        end
    end
end

function [muMin,wcMax,allStable,pmMin,gmMin_dB,maxThrottleRate,details] = robustnessMetrics(sysc,c,cfg)
% Check every operating point and load in both:
%   (1) continuous-time loop: continuous plant + continuous controller
%   (2) sampled-data loop: ZOH plant + Tustin-discretized controller
%
% The complete return ratio is scalar because the plant has one measured
% output and the controller maps that error to the two actuator channels:
% L = Plant(1x2) * Scaling(2x2) * Controller(2x1).

    M = cfg.M;
    modelIndices = find([M.delta_u_nom] == cfg.du_nom);
    if isempty(modelIndices)
        error('No robustness models for delta_u_nom = %g.',cfg.du_nom);
    end

    muMin = inf;
    wcMax = 0;
    pmMin = inf;
    gmMin_dB = inf;
    maxThrottleRate = 0;
    allStable = true;

    % Detailed per-case diagnostics (one row per operating point/load/timebase).
    dSpeed = [];
    dLoad = [];
    dType = {};
    dStable = [];
    dPopen = [];
    dZclosed = [];
    dMu = [];
    dWc = [];
    dPM = [];
    dGM = [];
    dThrottleRate = [];

    kl = @(P,w0) P/(w0^2*cfg.S.eta_gen*cfg.S.Theta_e);

    for j = modelIndices
        for loadPower = [0 cfg.loadOn]
            Aj = M(j).A;
            iw_j = find(abs(M(j).C) > 0.5,1);
            if isempty(iw_j)
                error('Could not identify engine-speed state in robustness model %d.',j);
            end

            Aj(iw_j,iw_j) = Aj(iw_j,iw_j) + ...
                kl(loadPower,M(j).omega_e_nom);

            Pj = ss(Aj,M(j).B,M(j).C,M(j).D);
            Pj.TimeUnit = 'seconds';

            Sc = diag([c.ISCS_Tu(1,1)/M(j).u_alpha_nom, ...
                       c.ISCS_Tu(2,2)/M(j).delta_u_nom]) * ...
                       (M(j).omega_e_nom/c.ISCS_Ty);

            % Continuous-time return ratio.
            Lc = Pj*Sc*sysc;
            if ~issiso(Lc)
                error('Continuous return ratio must be SISO, but is %dx%d.', ...
                    size(Lc,1),size(Lc,2));
            end

            [mc,sc,pc,gc,PoC,Zc,stableC] = ...
                singleLoopMetrics(Lc,cfg.wRobustC,false);

            % Sampled-data return ratio: ZOH-discretized plant + deployed
            % Tustin controller. Frequencies are limited below pi/Ts.
            Pjd = c2d(Pj,cfg.Ts,'zoh');

            % Closed-loop controller command for a normalized speed-reference
            % step. Convert the first controller output back to throttle [%]
            % and compute the peak one-sample command slew in [%/s].
            UrefClosed = feedback(c.sysd,Pjd*Sc);
            if ~isstable(UrefClosed)
                throttleRate = inf;
            else
                throttleCommand = UrefClosed(1,1);
                nRate = max(2,round(cfg.rateTestDuration/cfg.Ts)+1);
                tRate = (0:nRate-1)'*cfg.Ts;
                rRate = (cfg.rateTestStepRadS/c.ISCS_Ty)*ones(size(tRate));
                uThrottleNorm = lsim(throttleCommand,rRate,tRate);
                uThrottlePct = c.ISCS_Tu(1,1)*uThrottleNorm(:);
                throttleRate = max(abs(diff(uThrottlePct)/cfg.Ts));
                if isempty(throttleRate) || ~isfinite(throttleRate)
                    throttleRate = inf;
                end
            end
            maxThrottleRate = max(maxThrottleRate,throttleRate);

            Ld = Pjd*Sc*c.sysd;
            if ~issiso(Ld)
                error('Discrete return ratio must be SISO, but is %dx%d.', ...
                    size(Ld,1),size(Ld,2));
            end

            [md,sd,pd,gd,PoD,Zd,stableD] = ...
                singleLoopMetrics(Ld,cfg.wRobustD,true);

            muMin = min([muMin,mc,md]);
            wcMax = max([wcMax,sc,sd]);
            pmMin = min([pmMin,pc,pd]);
            gmMin_dB = min([gmMin_dB,gc,gd]);
            allStable = allStable && stableC && stableD;

            dSpeed(end+1,1) = M(j).omega_e_nom; %#ok<AGROW>
            dLoad(end+1,1) = loadPower; %#ok<AGROW>
            dType{end+1,1} = 'continuous'; %#ok<AGROW>
            dStable(end+1,1) = double(stableC); %#ok<AGROW>
            dPopen(end+1,1) = PoC; %#ok<AGROW>
            dZclosed(end+1,1) = Zc; %#ok<AGROW>
            dMu(end+1,1) = mc; %#ok<AGROW>
            dWc(end+1,1) = sc; %#ok<AGROW>
            dPM(end+1,1) = pc; %#ok<AGROW>
            dGM(end+1,1) = gc; %#ok<AGROW>
            dThrottleRate(end+1,1) = NaN; %#ok<AGROW>

            dSpeed(end+1,1) = M(j).omega_e_nom; %#ok<AGROW>
            dLoad(end+1,1) = loadPower; %#ok<AGROW>
            dType{end+1,1} = 'sampled-data'; %#ok<AGROW>
            dStable(end+1,1) = double(stableD); %#ok<AGROW>
            dPopen(end+1,1) = PoD; %#ok<AGROW>
            dZclosed(end+1,1) = Zd; %#ok<AGROW>
            dMu(end+1,1) = md; %#ok<AGROW>
            dWc(end+1,1) = sd; %#ok<AGROW>
            dPM(end+1,1) = pd; %#ok<AGROW>
            dGM(end+1,1) = gd; %#ok<AGROW>
            dThrottleRate(end+1,1) = throttleRate; %#ok<AGROW>
        end
    end

    details = table(dSpeed,dLoad,dType,dStable,dPopen,dZclosed,dMu,dWc,dPM,dGM,dThrottleRate, ...
        'VariableNames',{'Speed_rad_s','Load_W','Model','Stable', ...
        'OpenLoopUnstablePoles_P','ClosedLoopUnstablePoles_Z', ...
        'NyquistDistance','MaxCrossover_rad_s','MinPhaseMargin_deg', ...
        'MinGainMargin_dB','PeakThrottleRate_pct_s'});
end

function [mu,wc,pmMin,gmMin_dB,Popen,Zclosed,stableLoop] = singleLoopMetrics(L,wGrid,isDiscrete)
% Frequency-domain margins and the Nyquist return-difference distance.
% The exact closed-loop pole test is used for the Nyquist stability decision.

    CL = feedback(L,1);
    stableCL = isstable(CL);

    pOL = pole(L);
    pCL = pole(CL);

    if isDiscrete
        Popen = sum(abs(pOL) > 1);
        Zclosed = sum(abs(pCL) >= 1);
    else
        Popen = sum(real(pOL) > 0);
        Zclosed = sum(real(pCL) >= 0);
    end

    AM = allmargin(L);
    % The exact closed-loop pole test is the stability decision. PM/GM are
    % retained as diagnostics only; in an open-loop-unstable plant with
    % multiple crossings, classical margins must not override pole stability.
    stableLoop = stableCL && (Zclosed == 0);

    wcAll = AM.PMFrequency(:);
    pmAll = AM.PhaseMargin(:);
    validPM = isfinite(wcAll) & wcAll > 0 & isfinite(pmAll);
    wcAll = wcAll(validPM);
    pmAll = pmAll(validPM);

    if isempty(wcAll)
        % A loop with no 0-dB crossing is not accepted as "below 5 rad/s":
        % it is marked infeasible by assigning wc = Inf and PM = -Inf.
        wc = inf;
        pmMin = -inf;
    else
        wc = max(wcAll);
        pmMin = min(pmAll);
    end

    gmAll = AM.GainMargin(:);
    gmAll = gmAll(~isnan(gmAll) & gmAll >= 0);
    if isempty(gmAll)
        % No -180-degree crossing => unbounded classical gain margin.
        gmMin_dB = inf;
    else
        gmMin_dB = min(20*log10(gmAll));
    end

    response = squeeze(freqresp(L,wGrid));
    response = response(:);
    if isempty(response) || any(~isfinite(response))
        mu = 0;
    else
        % For real-coefficient systems the negative-frequency branch is the
        % complex conjugate, so the minimum distance is captured by w >= 0.
        mu = min(abs(1 + response));
    end

end


function plotWorstCaseNyquist(details,c,cfg)
% Plot the Nyquist curve of the row with the smallest sampled return
% difference. Pole counts P and Z are in the details table.

    if isempty(details)
        return;
    end

    [~,idx] = min(details.NyquistDistance);
    row = details(idx,:);

    j = find([cfg.M.delta_u_nom] == cfg.du_nom & ...
             abs([cfg.M.omega_e_nom] - row.Speed_rad_s) < 1e-8,1);
    if isempty(j)
        warning('Could not identify the worst-case model for Nyquist plotting.');
        return;
    end

    Aj = cfg.M(j).A;
    iw = find(abs(cfg.M(j).C) > 0.5,1);
    if isempty(iw)
        warning('Could not identify speed state for Nyquist plotting.');
        return;
    end

    Pload = row.Load_W;
    kl = Pload/(cfg.M(j).omega_e_nom^2*cfg.S.eta_gen*cfg.S.Theta_e);
    Aj(iw,iw) = Aj(iw,iw) + kl;

    Pj = ss(Aj,cfg.M(j).B,cfg.M(j).C,cfg.M(j).D);
    Pj.TimeUnit = 'seconds';

    Sc = diag([c.ISCS_Tu(1,1)/cfg.M(j).u_alpha_nom, ...
               c.ISCS_Tu(2,2)/cfg.M(j).delta_u_nom]) * ...
               (cfg.M(j).omega_e_nom/c.ISCS_Ty);

    if strcmp(row.Model{1},'continuous')
        Lplot = Pj*Sc*c.sysc;
    else
        Pjd = c2d(Pj,cfg.Ts,'zoh');
        Lplot = Pjd*Sc*ss(c.ISCS_Ad,c.ISCS_Bd,c.ISCS_Cd,c.ISCS_Dd,cfg.Ts);
    end

    figure('Name','Worst-case Nyquist plot');
    nyquist(Lplot);
    grid on;
    title(sprintf('Worst-case Nyquist: %.1f rad/s, %.0f W, %s', ...
        row.Speed_rad_s,row.Load_W,row.Model{1}));
end

function outputText = runCompetitionTest(controllerFile,seed)
    oldVisibility = get(groot,'DefaultFigureVisible');
    figuresBefore = findall(groot,'Type','figure');
    cleanupObject = onCleanup(@() restoreTestFigures(oldVisibility,figuresBefore));
    set(groot,'DefaultFigureVisible','off');
    outputText = evalc('test_controller(controllerFile,seed=seed);');
    clear cleanupObject
end

function restoreTestFigures(oldVisibility,figuresBefore)
    try
        figuresAfter = findall(groot,'Type','figure');
        newFigures = setdiff(figuresAfter,figuresBefore);
        if ~isempty(newFigures)
            close(newFigures);
        end
    catch
        % Still restore global figure visibility below.
    end
    set(groot,'DefaultFigureVisible',oldVisibility);
end

function [J,Jtracking,Jthrottle,minSpeed,rmsError] = parseCompetitionOutput(outputText)
    num = '([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)';
    patternJ = ['J\s*=\s*',num, ...
        '\s*\(tracking\s*',num, ...
        '\s*\+\s*throttle activity\s*',num];
    tokJ = regexp(outputText,patternJ,'tokens','once','ignorecase');

    patternSpeed = ['speed:\s*min\s*',num, ...
        '\s*rad/s[^\r\n]*?RMS error\s*',num,'\s*rad/s'];
    tokSpeed = regexp(outputText,patternSpeed,'tokens','once','ignorecase');

    if isempty(tokJ) || numel(tokJ) < 3
        error('Could not parse J/tracking/throttle activity from test_controller output.');
    end
    if isempty(tokSpeed) || numel(tokSpeed) < 2
        error('Could not parse minimum speed/RMS error from test_controller output.');
    end

    J = str2double(tokJ{1});
    Jtracking = str2double(tokJ{2});
    Jthrottle = str2double(tokJ{3});
    minSpeed = str2double(tokSpeed{1});
    rmsError = str2double(tokSpeed{2});
    if any(~isfinite([J,Jtracking,Jthrottle,minSpeed,rmsError]))
        error('Parsed competition metrics contain non-finite values.');
    end
end

function r = candidateRank(m,cfg)
% Lexicographic best-effort ranking.
% Priority is deliberately safety-first:
%   1) valid test result
%   2) stable continuous AND sampled-data closed loops
%   3) meet the nonlinear 50 rad/s minimum (or maximize worst min speed)
%   4) meet crossover < 5 rad/s (or minimize excess)
%   5) prefer larger Nyquist return-distance
%   6) prefer lower peak slew, then lower official competition J
%
% This prevents a candidate with min speed 43 rad/s from being chosen over
% a candidate with min speed 51 rad/s just because its peak slew is smaller.

    if ~m.valid || ~isfinite(m.J)
        r = 1e15;
        return;
    end

    % Unstable candidates are always ranked behind any stable candidate.
    if ~m.allStable
        r = 1e12 + 1e6*max(0,cfg.stallLimit-m.minSpeed) + ...
            1e3*max(0,m.wcMax-cfg.wcLimit) + min(max(m.J,0),1e6);
        return;
    end

    % First priority after stability: never prefer a stall-limit violation
    % over a controller that has passed the nonlinear minimum-speed test.
    speedDeficit = max(0,cfg.stallLimit-m.minSpeed);
    if speedDeficit > 0
        if isfinite(m.peakThrottleRate), slew = min(max(m.peakThrottleRate,0),1e4);
        else, slew = 1e4; end
        r = 1e9 + 1e6*speedDeficit + ...
            1e2*max(0,m.wcMax-cfg.wcLimit) + ...
            10*max(0,cfg.muReference-m.muMin) + ...
            0.01*slew + 0.01*min(max(m.J,0),1e7);
        return;
    end

    % Among controllers that pass the stall limit, prioritize crossover.
    wcExcess = max(0,m.wcMax-cfg.wcLimit);
    if wcExcess > 0
        if isfinite(m.peakThrottleRate), slew = min(max(m.peakThrottleRate,0),1e4);
        else, slew = 1e4; end
        r = 1e6 + 1e4*wcExcess + ...
            100*max(0,cfg.muReference-m.muMin) + ...
            0.25*slew + ...
            0.01*min(max(m.J,0),1e7);
        return;
    end

    % Fully passing candidates: choose lower J, with robustness and slew
    % as small tie-breakers (they are not competition hard limits).
    muPenalty = max(0,cfg.muReference-m.muMin);
    if isfinite(m.peakThrottleRate), slew = min(max(m.peakThrottleRate,0),1e4);
    else, slew = 1e4; end
    r = m.J + 50*muPenalty^2 + 0.05*slew;
end

function m = emptyMetrics()
    m = struct('valid',false,'feasible',false,'meetsWc',false, ...
        'meetsRate',false,'J',inf,'Jstd',inf,'tracking',inf,'throttle',inf, ...
        'minSpeed',NaN,'rms',NaN,'muMin',NaN,'wcMax',inf, ...
        'pmMin',-inf,'gmMin_dB',-inf,'peakThrottleRate',inf, ...
        'allStable',false,'score',inf,'seedJ',[],'seedMinSpeed',[], ...
        'error','');
end

function T = metricsToTable(P,M)
    n = size(P,1);
    rows = nan(n,23);
    for ii = 1:n
        mm = M(ii);
        rows(ii,:) = [mm.J,mm.Jstd,mm.tracking,mm.throttle, ...
            mm.minSpeed,mm.rms,mm.muMin,mm.wcMax,mm.pmMin,mm.gmMin_dB, ...
            mm.peakThrottleRate,double(mm.allStable),double(mm.feasible), ...
            double(mm.meetsWc),double(mm.meetsRate),mm.score,double(mm.valid),P(ii,:)];
    end
    T = array2table(rows,'VariableNames', ...
        {'Jmean','Jstd','Jtracking','Jthrottle','MinSpeed','RMSerror', ...
         'MuMin_diagnostic','WcMax','PMmin_deg_diagnostic','GMmin_dB_diagnostic', ...
         'PeakThrottleRate_pct_s_diagnostic','Stable','Feasible','MeetsWc','RateFinite', ...
         'DesignScore','Valid','rho','r1','r2','qw','qobs','K1'});
end

function saveCompetitionFile(fileName,c)
    % Enforce the competition interface before writing any MAT file.
    expected = {[12 12],[12 1],[2 12],[2 1],[2 2],[1 1]};
    actual = {size(c.ISCS_Ad),size(c.ISCS_Bd),size(c.ISCS_Cd), ...
              size(c.ISCS_Dd),size(c.ISCS_Tu),size(c.ISCS_Ty)};
    names = {'ISCS_Ad','ISCS_Bd','ISCS_Cd','ISCS_Dd','ISCS_Tu','ISCS_Ty'};
    for kk = 1:numel(names)
        if ~isequal(actual{kk},expected{kk})
            error('Competition dimension mismatch: %s is %s, expected %s.', ...
                names{kk},mat2str(actual{kk}),mat2str(expected{kk}));
        end
    end

    ISCS_Ad = c.ISCS_Ad; %#ok<NASGU>
    ISCS_Bd = c.ISCS_Bd; %#ok<NASGU>
    ISCS_Cd = c.ISCS_Cd; %#ok<NASGU>
    ISCS_Dd = c.ISCS_Dd; %#ok<NASGU>
    ISCS_Tu = c.ISCS_Tu; %#ok<NASGU>
    ISCS_Ty = c.ISCS_Ty; %#ok<NASGU>
    Obs_Cy = c.Obs_Cy; %#ok<NASGU>
    save(fileName,'ISCS_Ad','ISCS_Bd','ISCS_Cd','ISCS_Dd', ...
        'ISCS_Tu','ISCS_Ty','Obs_Cy');
end

function P = clampCandidates(P,pMin,pMax)
    P = min(max(P,repmat(pMin,size(P,1),1)),repmat(pMax,size(P,1),1));
end

function tf = isDuplicate(p,P)
    if isempty(P)
        tf = false;
        return;
    end
    rhoClose = abs(P(:,1)-p(1)) < 1e-8;
    logP = log10(P(:,2:end));
    logp = log10(p(2:end));
    otherClose = all(abs(logP-logp) < 1e-7,2);
    tf = any(rhoClose & otherClose);
end

function printParameters(p)
    fprintf('rho=%.4g, r1=%.4g, r2=%.4g, qw=%.4g, qobs=%.3e, K1=%.4g\n', ...
        p(1),p(2),p(3),p(4),p(5),p(6));
end

function printMetrics(m,cfg)
    if ~m.valid
        fprintf('Candidate evaluation failed: %s\n',m.error);
        return;
    end
    fprintf('J=%.2f +/- %.2f | tracking=%.2f | throttle activity=%.2f\n', ...
        m.J,m.Jstd,m.tracking,m.throttle);
    fprintf('min speed=%.2f rad/s | RMS=%.2f | min|1+L|=%.4f | wcMax=%.4f rad/s\n', ...
        m.minSpeed,m.rms,m.muMin,m.wcMax);
    fprintf('PMmin=%.2f deg (diagnostic) | GMmin=%.2f dB (diagnostic)\n', ...
        m.pmMin,m.gmMin_dB);
    fprintf('peak throttle slew=%.4g %%/s (diagnostic) | stable=%d | feasible=%d\n', ...
        m.peakThrottleRate,m.allStable,m.feasible);
    if ~m.feasible
        reasons = {};
        if ~m.allStable, reasons{end+1} = 'closed-loop stability'; end %#ok<AGROW>
        if m.minSpeed < cfg.stallLimit
            reasons{end+1} = sprintf('minimum speed < %.1f rad/s',cfg.stallLimit); %#ok<AGROW>
        end
        if ~(isfinite(m.wcMax) && m.wcMax < cfg.wcLimit)
            reasons{end+1} = sprintf('crossover >= %.2f rad/s',cfg.wcLimit); %#ok<AGROW>
        end
        fprintf('Rejected because: %s\n',strjoin(reasons,', '));
    end
    fprintf('Design score=%.2f | official competition J=%.2f\n',m.score,m.J);
    fprintf('Nyquist distance and peak slew are diagnostics, not hard constraints.\n');
end
