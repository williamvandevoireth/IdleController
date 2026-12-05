%% LQGI_run_Jeremie.m  -  Jeremie's LQGI idle speed controller: linearization, design, robustness check, competition file
% Design idea (from the analysis of the cost J on the shared bench, README section 7):
%   - about 85-90 % of J is throttle activity caused by measurement noise, and moving the ignition is free in J
%   - so the ignition does the fast work and the throttle stays calm: large nominal retardation (-30 degCA, the range
%     suggested by the assistants is -40...-10) gives the ignition a large upward torque reserve; the k_max^2.5 penalty
%     (1.80 at -30) only multiplies the tracking term, which is the small part of J
%   - robustness: the weights were chosen by a search on a replica of the shared bench (random references and load,
%     recorded noise), requiring no stall on 3 random profiles AND on 9 parameter variants (inertia -15/+25 %,
%     alpha1 +/-20 %, Vm x0.6 and x1.5, eta0 -10 %, beta0 +30 %, gamma0 -10 %), and min|1+L| >= 0.5 at 70-200 rad/s
% The plant is linearized here at the design point (90 rad/s, -30 degCA), because LinModels_bench.mat only holds -7 and -15 degCA.
% Run time: about 2-4 minutes (5 steady-state searches); the linear models are cached in LinModels_Jeremie.mat.

pd = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});   pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];   addpath(strjoin(pd(isfolder(pd)), pathsep));
main
myDir = fileparts(mfilename('fullpath'));
ident = load('ident_fit_bench.mat').ident;          % parameters identified on our bench recordings

w_design = 90;      % rad/s   design speed
du_nom   = -30;     % degCA   nominal ignition retardation (ignition reserve; k_max^2.5 = 1.80)
P_design = 900;     % W       linearized constant-power load added to the design model (robustness at low speed)
r1       = 0.06;   % penalty on u_alpha (normalized)
r2       = 0.675;    % penalty on delta_u (normalized)
qw       = 45;      % output weight, Q = qw*C'*C
qobs     = 0.9e-5;    % observer weight (larger = slower observer, less throttle noise)
K1       = 4.4;    % scaling of the integrator state of the extension
Ts       = 1e-3;    % s
saveFile = 'controller1_Leon_Jeremie.mat';
checkSpeeds = [70 100 140 200]; % rad/s, robustness check (load off and 1.2 kW on)


%% Display initialized parameters in MATLAB console

fprintf('\n========================================\n');
fprintf('       CONTROLLER DESIGN PARAMETERS\n');
fprintf('========================================\n');

fprintf('w_design   = %.1f rad/s\n', w_design);
fprintf('du_nom     = %.1f degCA\n', du_nom);
fprintf('P_design   = %.1f W\n', P_design);
fprintf('r1         = %.3f\n', r1);
fprintf('r2         = %.2f\n', r2);
fprintf('qw         = %.1f\n', qw);
fprintf('qobs       = %.1e\n', qobs);
fprintf('K1         = %.2f\n', K1);
fprintf('Ts         = %.1e s\n', Ts);
fprintf('saveFile   = %s\n', saveFile);
fprintf('checkSpeeds = %s rad/s\n', mat2str(checkSpeeds));

fprintf('========================================\n\n');
%% ---------------- linear models (cached) ----------------
cacheFile = fullfile(myDir, 'LinModels_Leon.mat');
speeds = unique([w_design checkSpeeds]);
LM = struct([]);
if isfile(cacheFile), C0 = load(cacheFile); LM = C0.LM; end
for w = speeds
    if isempty(LM) || ~any(abs([LM.omega_e_nom]-w) < 0.5 & [LM.delta_u_nom] == du_nom)
        fprintf('linearizing at %g rad/s, %g degCA ...\n', w, du_nom);
        L1 = linAt(w, du_nom, ident, constants, limits, data);
        if isempty(LM), LM = L1; else, LM(end+1) = L1; end
        save(cacheFile, 'LM');
    end
end
pick = @(w) LM(find(abs([LM.omega_e_nom]-w) < 0.5 & [LM.delta_u_nom] == du_nom, 1));
Lm = pick(w_design);
fprintf('design point: %.1f rad/s, u_alpha_nom %.4f %%, p_m %.0f Pa, delta_u_nom %g degCA\n', Lm.omega_e_nom, Lm.u_alpha_nom, Lm.p_m_nom, du_nom);

%% ---------------- design model ----------------
As = Lm.A;  Bs = Lm.B;  Cs = Lm.C;  Ds = Lm.D;
iw = find(abs(Cs) > 0.5, 1);                         % speed state (y = normalized omega_e)
kl = @(P,w) P/(w^2*constants.eta_gen*ident.Theta_e); % linearized constant-power load, 1/s
As(iw,iw) = As(iw,iw) + kl(P_design, Lm.omega_e_nom);
[Tb,Ab] = balance(As);  Bb = Tb\Bs;  Cb = Cs*Tb;     % rescale the states (Pade companion forms)


%% ---------------- LQGI design ----------------

Ae = 0;
Be = [1 0];
Ce = [K1; 0];
De = eye(2);

n = size(Ab,1);

A = [Ab, Bb*Ce;
     zeros(1,n), Ae];

B = [Bb*De;
     Be];

C = [Cb, Ds*Ce];

%% 1. State feedback controller

K = lqr(A, B, qw*(C'*C), diag([r1 r2]));

pFB = eig(A-B*K);
alphaFB = -max(real(pFB));

%% 2. Standard LQR observer (current baseline)

Lg_lqr = lqr(A', C', B*B', qobs)';

pOBS_lqr = eig(A-Lg_lqr*C);
alphaOBS_lqr = -max(real(pOBS_lqr));

fprintf('\n========================================\n');
fprintf('       STANDARD LQR OBSERVER\n');
fprintf('========================================\n');

fprintf('Feedback decay rate: %.6f 1/s\n', alphaFB);
fprintf('Observer decay rate: %.6f 1/s\n', alphaOBS_lqr);
fprintf('Observer/feedback ratio: %.4f\n', ...
    alphaOBS_lqr/alphaFB);

%% 3. Alternative observer with pole placement

pA = eig(A);
p_des = pA;

% Move the slow complex pair
idxSlow = abs(imag(pA)) > 0.5 & real(pA) > -1;
p_des(idxSlow) = -0.8 + 1i*imag(pA(idxSlow));

% Move the integrator pole
idxInt = abs(pA) < 1e-8;
p_des(idxInt) = -0.8;

fprintf('\n========================================\n');
fprintf('       OBSERVER POLE PLACEMENT\n');
fprintf('========================================\n');

try

    Lg_place = place(A', C', p_des)';

    pOBS_place = eig(A-Lg_place*C);
    alphaOBS_place = -max(real(pOBS_place));

    fprintf('Feedback decay rate: %.6f 1/s\n', alphaFB);
    fprintf('Observer decay rate: %.6f 1/s\n', alphaOBS_place);
    fprintf('Observer/feedback ratio: %.4f\n', ...
        alphaOBS_place/alphaFB);

    fprintf('Observer gain norm: %.4e\n', ...
        norm(Lg_place,'fro'));

    disp('Observer poles:');
    disp(pOBS_place);

catch ME

    fprintf('Pole placement failed:\n%s\n', ME.message);

    Lg_place = [];
end

%% 4. Check numerical observability

Ob = obsv(A,C);
sOb = svd(Ob);

fprintf('\nObservability matrix:\n');
fprintf('Rank: %d / %d\n', rank(Ob), size(A,1));
fprintf('sigma_min/sigma_max: %.3e\n', sOb(end)/sOb(1));

%% 5. Select observer

observerMode = "lqr";  % "lqr" or "place"

switch observerMode

    case "lqr"
        Lg = Lg_lqr;

    case "place"
        if isempty(Lg_place)
            error('Pole-placement observer unavailable.');
        end
        Lg = Lg_place;

    otherwise
        error('Unknown observer mode.');
end

pOBS_selected = eig(A-Lg*C);
alphaOBS_selected = -max(real(pOBS_selected));

fprintf('\nSelected observer: %s\n', observerMode);
fprintf('Observer decay rate: %.6f 1/s\n', alphaOBS_selected);
fprintf('Observer/feedback ratio: %.4f\n', alphaOBS_selected/alphaFB);
fprintf('Observer gain norm: %.4e\n', norm(Lg,'fro'));
%% 6. Build controller realization

nx = size(A,1);
Dc = zeros(2,1);

ISCS_Ac = [Ae, -Be*K;
           zeros(nx,1), A-B*K-Lg*C];

ISCS_Bc = [Be*Dc;
           -Lg];

ISCS_Cc = [Ce, -De*K];
ISCS_Dc = De*Dc;

sysc = ss(ISCS_Ac, ISCS_Bc, ISCS_Cc, ISCS_Dc);
sysd = c2d(sysc, Ts, 'tustin');

ISCS_Ad = sysd.A;
ISCS_Bd = sysd.B;
ISCS_Cd = sysd.C;
ISCS_Dd = sysd.D;

ISCS_Tu = diag([Lm.u_alpha_nom, du_nom]);
ISCS_Ty = Lm.omega_e_nom;
% Zugehoerigen stationaeren Betriebspunkt fuer test_controller speichern
ISCS_p_m_nom = Lm.p_m_nom;
ISCS_Q_nom = Lm.Q_nom;
fprintf('slowest pole: state feedback %.2f, observer %.2f 1/s\n', min(abs(real(eig(A-B*K)))), min(abs(real(eig(A-Lg*C)))));



%% ---------------- robustness over the operating range ----------------

w = logspace(-2, 3, 3000);

fprintf('\n');
fprintf('============================================================\n');
fprintf('       FREQUENZANALYSE DER BEIDEN STELLPFADE\n');
fprintf('============================================================\n');

fprintf([' omega  load | stable | min|1+L| | ' ...
         'wc_throttle [rad/s] | wc_ignition [rad/s] | wc_total [rad/s]\n']);

allStable = true;
muMin = inf;

for wj = checkSpeeds

    Mj = pick(wj);

    for P = [0 1200]

        % Lineares Modell inklusive Last
        Aj = Mj.A;
        Aj(iw,iw) = Aj(iw,iw) + kl(P, Mj.omega_e_nom);

        % Skalierung Controller -> Modell
        Sc = diag([ISCS_Tu(1,1)/Mj.u_alpha_nom, 1]) ...
             * (Mj.omega_e_nom/ISCS_Ty);

        % Vollstaendige Pflanzenstrecke
        Pj = ss(Aj, Mj.B, Mj.C, Mj.D);

        % Skalierter Controller
        Cscaled = Sc * sysc;

        % -----------------------------------------------------
        % 1. Gesamte offene Schleife
        % -----------------------------------------------------

        % Wichtig: Gemeinsame Zustandsraumrealisierung behalten!
        Lj_full = Pj * Cscaled;

        % Frequenzgang der gesamten Schleife
        Lw = squeeze(freqresp(Lj_full, w));

        % Robustheitsreserve
        mu = min(abs(1 + Lw));

        % Stabilitaet mit vollstaendiger Systemrealisierung
        CL = feedback(Lj_full, 1);
        st = isstable(CL);

        % -----------------------------------------------------
        % 2. Einzelne Stellpfade
        % -----------------------------------------------------

        P_throttle = ss(Aj, Mj.B(:,1), Mj.C, Mj.D(:,1));
        P_ignition = ss(Aj, Mj.B(:,2), Mj.C, Mj.D(:,2));

        L_throttle = P_throttle * Cscaled(1,1);
        L_ignition = P_ignition * Cscaled(2,1);

        Lth = squeeze(freqresp(L_throttle, w));
        Lig = squeeze(freqresp(L_ignition, w));

        % Einzelne Crossover-Frequenzen
        wc_throttle = findGainCrossings(w, abs(Lth));
        wc_ignition = findGainCrossings(w, abs(Lig));
        wc_total = findGainCrossings(w, abs(Lw));

        % -----------------------------------------------------
        % 3. Kontrolle der Pfadzerlegung
        % -----------------------------------------------------

        branchError = max(abs(Lw - (Lth + Lig)));

        % Ausgabe
        fprintf(['%5.0f %5.0f | %4d | %7.3f | ' ...
                 '%-19s | %-19s | %-19s\n'], ...
            Mj.omega_e_nom, P, st, mu, ...
            formatWC(wc_throttle), ...
            formatWC(wc_ignition), ...
            formatWC(wc_total));

        fprintf('       Pfadzerlegungsfehler: %.3e\n', branchError);

        allStable = allStable && st;
        muMin = min(muMin, mu);

    end
end

fprintf('\n============================================================\n');
fprintf('GESAMTERGEBNIS\n');
fprintf('============================================================\n');

fprintf('Alle untersuchten Faelle stabil: %d\n', allStable);
fprintf('Schlechteste Robustheitsreserve: %.4f\n', muMin);
fprintf('Robustheitskriterium >= 0.5 erfuellt: %d\n', muMin >= 0.5);

fprintf('============================================================\n\n');



%% ---------------- competition file and closed-loop test ----------------
save(fullfile(myDir, saveFile), ...
    'ISCS_Ad', 'ISCS_Bd', 'ISCS_Cd', ...
    'ISCS_Dd', 'ISCS_Tu', 'ISCS_Ty', ...
    'ISCS_p_m_nom', 'ISCS_Q_nom');
fprintf('saved %s\n', saveFile);
test_controller(fullfile(myDir, saveFile));

%% ======================= local function =======================
function L = linAt(omega_target, delta_u_nom, ident, constants, limits, data) %#ok<INUSL>
% Linearization of Engine_Plant_Norm at (omega_target, delta_u_nom), same steps as LinNom_bench.m.
% The Simulink models read their parameters from the base workspace, so they are put there.
    theta_a_nom = mean(data.meas.T_a.signals.values);   p_a_nom = mean(data.meas.p_a.signals.values);
    theta_m_nom = mean(data.meas.T_m.signals.values);   p_e_nom = mean(data.meas.p_e.signals.values);
    V = struct('ident',ident,'theta_a_nom',theta_a_nom,'p_a_nom',p_a_nom,'theta_m_nom',theta_m_nom,'p_e_nom',p_e_nom,'delta_u_nom',delta_u_nom);
    f = fieldnames(V);  for i = 1:numel(f), assignin('base', f{i}, V.(f{i})); end
    model = 'Engine_Plant_SteadyState';  model_norm = 'Engine_Plant_Norm';
    load_system(model);  set_param(model,'StopTime','90');  load_system(model_norm);
    for name = {'omega_e','mdot_beta','p_m'}
        ln = find_system(model,'FindAll','on','Type','line','Name',name{1});
        set_param(get_param(ln(1),'SrcPortHandle'),'DataLogging','on');
    end
    u_alpha_nom = fzero(@(u) ssRun(model,u) - omega_target, [0.3 8], optimset('TolX',1e-5));
    [omega_e_nom, mdot_beta_nom, p_m_nom, drift] = ssRun(model, u_alpha_nom);
    Q_nom = mdot_beta_nom/omega_e_nom;
    tau_IPS = 2*pi/omega_e_nom;  tau_seg = 2*pi/(5*omega_e_nom);
    [num1,den1] = pade(tau_IPS,4);  [A1,B1,C1,D1] = tf2ss(num1,den1);
    [num2,den2] = pade(tau_seg,4);  [A2,B2,C2,D2] = tf2ss(num2,den2);
    x0_1 = -A1\B1;   x0_2 = -A2\B2;
    V = struct('u_alpha_nom',u_alpha_nom,'omega_e_nom',omega_e_nom,'p_m_nom',p_m_nom,'Q_nom',Q_nom, ...
               'A1',A1,'B1',B1,'C1',C1,'D1',D1,'x0_1',x0_1,'A2',A2,'B2',B2,'C2',C2,'D2',D2,'x0_2',x0_2);
    f = fieldnames(V);  for i = 1:numel(f), assignin('base', f{i}, V.(f{i})); end
    [~,x0] = feval(model_norm,[],[],[],'sizes');
    [A,B,C,D] = linmod(model_norm, x0, [1;1]);
    %% Observer pole investigation

    qobs_test = [1e-7 1e-6 1e-5 1e-4 1e-3 ...
        1e-2 1e-1 1 20];

    fprintf('\n============================================\n');
    fprintf('          OBSERVER POLE INVESTIGATION\n');
    fprintf('============================================\n');

    for q = qobs_test

        Ltest = lqr(A', C', B*B', q)';

        pOBS = eig(A - Ltest*C);

        % Rechtsliegender Pol = langsamster Modus
        [~, idx] = max(real(pOBS));
        pSlow = pOBS(idx);

        alphaOBS = -real(pSlow);

        stable = all(real(pOBS) < 0);

        fprintf(['qobs = %9.1e | alpha = %10.6f | ' ...
            'slow pole = %10.6f %+10.6fi | ' ...
            'stable = %d | norm(L) = %.4e\n'], ...
            q, alphaOBS, real(pSlow), imag(pSlow), ...
            stable, norm(Ltest,'fro'));

    end
    fprintf('   u_alpha_nom %.4f %%, drift over last 5 s %.3f rad/s, max Re(eig) %.3f\n', u_alpha_nom, drift, max(real(eig(A))));
    L = struct('A',A,'B',B,'C',C,'D',D,'omega_e_nom',omega_e_nom,'u_alpha_nom',u_alpha_nom,'delta_u_nom',delta_u_nom, ...
               'p_m_nom',p_m_nom,'Q_nom',Q_nom,'drift',drift);
end

function [w, mb, pm, drift] = ssRun(model, u)
    in  = Simulink.SimulationInput(model);
    in  = in.setVariable('u_alpha_nom', u);
    out = sim(in);
    s   = out.logsout.get('omega_e').Values;   k = s.Time >= s.Time(end)-10;     % average over the last 10 s
    w   = mean(s.Data(k));                                                     % (the low-speed model keeps a small oscillation)
    m1  = out.logsout.get('mdot_beta').Values;  mb = mean(m1.Data(m1.Time >= m1.Time(end)-10));
    p1  = out.logsout.get('p_m').Values;        pm = mean(p1.Data(p1.Time >= p1.Time(end)-10));
    drift = mean(s.Data(s.Time >= s.Time(end)-5)) - mean(s.Data(s.Time >= s.Time(end)-10 & s.Time < s.Time(end)-5));
end

%% Hilfsfunktion: Gain-Crossover-Frequenzen finden

function wc = findGainCrossings(w, magnitude)

w = w(:);
magnitude = magnitude(:);

magDB = 20*log10(max(magnitude, realmin));

% Exakte 0-dB-Durchtritte
exact = find(abs(magDB) < 1e-10);
wcExact = w(exact);

% Vorzeichenwechsel um 0 dB
idx = find(magDB(1:end-1).*magDB(2:end) < 0);

wcInterpolated = nan(numel(idx),1);

for k = 1:numel(idx)

    i = idx(k);

    fraction = -magDB(i) / ...
        (magDB(i+1)-magDB(i));

    logW = log10(w(i)) + ...
        fraction*(log10(w(i+1))-log10(w(i)));

    wcInterpolated(k) = 10^logW;

end

wc = sort(unique([wcExact; wcInterpolated]));

end


%% Hilfsfunktion: Frequenzen formatieren

function txt = formatWC(wc)

if isempty(wc)

    txt = 'kein Durchtritt';

else

    txt = sprintf('%.2f ', wc);

end

end
