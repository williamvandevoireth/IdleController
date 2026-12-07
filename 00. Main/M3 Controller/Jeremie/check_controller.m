function T = check_controller(files, opt)
%CHECK_CONTROLLER  The checks the assistant ran on 30.11, on the bench-calibrated plant (step 3 of the plan).
%
%   check_controller("controller3.mat")                      one file (path, or a name found by "which")
%   check_controller(["a.mat","b.mat"], plot=false)          several files, table only
%   T = check_controller(...)                                returns the table
%
%   Plant: Engine_Plant_Norm linearized at the profile speeds (84, 105, 157 rad/s) and the controller's own nominal ignition,
%   with the calibration found in step 2 (k_zeta x2, Vm x0.6), the constant-power load linearized (0 and 1150 W), and the
%   measurement delay of the bench: speed sensor (mean over one crank revolution, held until the next one: about one
%   revolution, 2*pi/omega) + 30 ms + the bench's one-sample delay after the controller. The delay is exact in the
%   frequency responses (exp(-j*w*tau)) and a 4th-order Pade approximation in the stability test.
%   Linear models are cached in LinModels_cal_Jeremie.mat (first call: about 1 min per speed and ignition value).
%
%   Printed per operating point: closed-loop stability, mu = min|1+L|, crossover of L, delay margin (extra delay that
%   makes the loop unstable, from every crossing of |L| = 1), phase-crossover frequency w180 (phase -180 deg) and the
%   gain |L(w180)| there (> 1 with an unstable loop: the bench oscillation is expected near w180), and the crossover of
%   each channel alone (throttle path P_alpha*C_alpha, ignition path P_zeta*C_zeta).
%   Requirements we set (README of the plan): stable everywhere, mu >= 0.5, delay margin >= 60 ms, crossover <= 4 rad/s,
%   throttle channel clearly slower than the ignition channel.
arguments
    files
    opt.speeds   (1,:) double = [84 105 157]
    opt.loads    (1,:) double = [0 1150]
    opt.kz_scale (1,1) double = 1.6       % k_zeta factor of the DYNAMIC ignition gain (oscillations of 30.11)
    opt.kz_static (1,1) double = 1        % k_zeta factor of the operating point (static means of 30.11, step 2h)
    opt.vm_scale (1,1) double = 0.7723    % Vm = 5.8e-3 m^3 (William's value from 30.11; 06.12: equal to x0.67 in closed loop, 1-3 % better open loop)
    opt.xd_meas  (1,1) double = 0         % s, extra measurement delay (none: the controller runs every ms)
    opt.nrev_ign (1,1) double = 1         % crank revolutions of extra IGNITION delay (step 2g, measured plant response)
    opt.plot     (1,1) logical = true
    opt.quiet    (1,1) logical = false
end
here = fileparts(mfilename('fullpath'));   m3 = fileparts(here);   main0 = fileparts(m3);
pd = fullfile(main0, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep), here);
files = string(files);

m   = getMain();
S   = load(fullfile(fileparts(mfilename('fullpath')), 'LinModels_bench_jeremie.mat'));
idn = S.ident;   idn.Vm = idn.Vm*opt.vm_scale;
cst = m.constants;   cst.k_zeta = cst.k_zeta*opt.kz_scale;
cacheFile = fullfile(here, 'LinModels_cal_Jeremie.mat');
LM = struct([]);   if isfile(cacheFile), LM = load(cacheFile).LM; end

Ts = 1e-3;   w = logspace(-1, 2.5, 2500).';   z = exp(1j*w*Ts);
T = table();
for f = files
    fp = f;   if ~isfile(fp), fp = string(which(f)); end
    if ~isfile(fp), error('File %s not found.', f); end
    c = load(fp);   [~, nm] = fileparts(fp);
    du = c.ISCS_Tu(2,2);
    % controller frequency response (2 x 1 per frequency), with the bench's one-sample delay after the controller
    Cf = zeros(2, numel(w));
    for k = 1:numel(w), Cf(:,k) = (c.ISCS_Cd*((z(k)*eye(size(c.ISCS_Ad,1)) - c.ISCS_Ad)\c.ISCS_Bd) + c.ISCS_Dd)/z(k); end
    Cc = d2c(ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Cd, c.ISCS_Dd, Ts), 'tustin');
    if opt.plot
        figure('Name', sprintf('check_controller: %s', nm));   clf;   leg = strings(0);
    end
    for ws = opt.speeds
        Lm = lin_cal(ws, du, opt.kz_static, opt.vm_scale, opt.kz_scale);
        for P = opt.loads
            A = Lm.A;   iw = find(abs(Lm.C) > 0.5, 1);
            A(iw,iw) = A(iw,iw) + P/(Lm.omega_e_nom^2*cst.eta_gen*idn.Theta_e);
            [Tb, A] = balance(A);   Bp = Tb\Lm.B;   Cp = Lm.C*Tb;          % the raw linmod model is badly scaled
            Sc  = diag([c.ISCS_Tu(1,1)/Lm.u_alpha_nom, c.ISCS_Tu(2,2)/Lm.delta_u_nom]) * (Lm.omega_e_nom/c.ISCS_Ty);
            tau = 2*pi/Lm.omega_e_nom + opt.xd_meas;
            Pf  = zeros(2, numel(w));
            for k = 1:numel(w), Pf(:,k) = (Cp*((1j*w(k)*eye(size(A,1)) - A)\Bp) + Lm.D).'; end
            dl  = exp(-1j*w*tau).';   tig = opt.nrev_ign*2*pi/Lm.omega_e_nom;   dlz = exp(-1j*w*tig).';
            La  = Pf(1,:).*Sc(1,1).*Cf(1,:).*dl;   Lz = Pf(2,:).*Sc(2,2).*Cf(2,:).*dl.*dlz;   L = La + Lz;
            % stability with a Pade approximation of the measurement delay
            [nd, dd] = pade(tau, 4);   [nz, dz] = pade(max(tig, 1e-6), 4);
            Lss = tf(nd, dd) * ss(A, Bp, Cp, Lm.D) * blkdiag(1, tf(nz, dz)) * Sc * Cc;
            stab = isstable(feedback(Lss, 1));
            % margins
            mu = min(abs(1 + L));
            [wc, dm] = crossings(w, L);
            pw = angle(L);   i180 = find(abs(diff(pw)) > pi);          % the wrapped phase jumps where it passes -180 deg
            if isempty(i180), w180 = NaN; g180 = NaN;
            else, [g180, j] = max(abs(L(i180)));   w180 = w(i180(j)); end
            wca = lastCross(w, La);   wcz = lastCross(w, Lz);
            % share of the ignition in the loop gain at the loop crossover (>= 0.5: the ignition does the fast work)
            if isnan(wc), shz = NaN; else, [~, ic] = min(abs(w - wc));   shz = abs(Lz(ic))/(abs(Lz(ic)) + abs(La(ic))); end
            % same share at twice the crossover (short times: the ignition must act first)
            if isnan(wc), sh2 = NaN; else, [~, ic] = min(abs(w - 2*wc));   sh2 = abs(Lz(ic))/(abs(Lz(ic)) + abs(La(ic))); end
            T = [T; table(string(nm), Lm.omega_e_nom, P, stab, mu, wc, 1e3*dm, w180, g180, wca, wcz, shz, sh2, ...
                 'VariableNames', {'file','omega','load_W','stable','mu','w_c','delay_margin_ms','w180','gain_at_w180','w_c_throttle','w_c_ignition','ign_share_wc','ign_share_2wc'})]; %#ok<AGROW>
            if opt.plot && P == 0
                subplot(2,2,1);  loglog(w, abs(L));  hold on;  subplot(2,2,3);  semilogx(w, rad2deg(unwrap(angle(L))));  hold on;
                leg(end+1) = sprintf('%.0f rad/s', Lm.omega_e_nom); %#ok<AGROW>
                if abs(ws - 105) < 1
                    subplot(2,2,1);  loglog(w, abs(La), 'b:', w, abs(Lz), 'r:', 'LineWidth', 1.2);
                    leg(end+1:end+2) = ["throttle loop alone, 105 rad/s", "ignition loop alone, 105 rad/s"];
                    subplot(2,2,2);  plot(real(L), imag(L), 'b');  hold on;  th = linspace(0, 2*pi, 200);
                    plot(-1 + 0.5*cos(th), 0.5*sin(th), 'r--', -1, 0, 'r+');  axis equal;  grid on;
                    xlim([-4 2]);  ylim([-3 3]);  title('Nyquist, 105 rad/s, no load (red: |1+L| = 0.5)');
                end
            end
        end
    end
    if opt.plot
        subplot(2,2,1);  grid on;  yline(1, 'k--');  ylabel('|L|');  title(sprintf('%s: open loop L = P C e^{-s\\tau}', strrep(nm,'_','\_')));  legend(leg, 'Location', 'southwest');
        subplot(2,2,3);  grid on;  yline(-180, 'k--');  ylabel('phase [deg]');  xlabel('\omega [rad/s]');
        subplot(2,2,4);
        ga = abs(Cf(1,:))*c.ISCS_Tu(1,1)/c.ISCS_Ty;   gz = abs(Cf(2,:))*abs(c.ISCS_Tu(2,2))/c.ISCS_Ty;
        loglog(w, ga, 'b', w, gz, 'r');  grid on;  xlabel('\omega [rad/s]');
        ylabel('|C|  [% or degCA per rad/s]');  legend('e \rightarrow u_\alpha (throttle, %)', 'e \rightarrow \Delta u_\zeta (ignition, degCA)', 'Location', 'best');
        title('controller channels (physical units)');
        save_fig_temp(gcf, sprintf('check_%s', nm));
    end
end
% ---- model-free test: loop gain with the plant response MEASURED on the bench (30.11) ----------------------------------
F = load(fullfile(here, 'bench_freqresp_3011.mat'));   grp = {F.omega_mean(:) < 115, F.omega_mean(:) > 115};
U = F.U(:);   D = F.D(:);   W = F.W(:);   w0v = F.w0(:);   wsg = [105 157];
for f = files
    fp = f;   if ~isfile(fp), fp = string(which(f)); end
    c = load(fp);   [~, nm] = fileparts(fp);
    for g = 1:2
        kk = grp{g};   w0 = mean(w0v(kk));   zz = exp(1j*w0*Ts);
        % hypothesis B: free least-squares fit of both paths;  hypothesis A: throttle path = calibrated model, ignition fitted
        PB = [U(kk) D(kk)]\W(kk);
        Lg = lin_cal(wsg(g), -30, opt.kz_static, opt.vm_scale, opt.kz_scale);   [Tb2, Ag] = balance(Lg.A);   Bg = Tb2\Lg.B;   Cg = Lg.C*Tb2;
        Pn = Cg*((1j*w0*eye(size(Ag,1)) - Ag)\Bg) + Lg.D;
        Pa = Pn(1)*Lg.omega_e_nom/Lg.u_alpha_nom*exp(-1j*w0*2*pi/Lg.omega_e_nom);
        r  = W(kk) - Pa*U(kk);   PA = [Pa; (D(kk)'*r)/(D(kk)'*D(kk))];
        Cz = (c.ISCS_Cd*((zz*eye(size(c.ISCS_Ad,1)) - c.ISCS_Ad)\c.ISCS_Bd) + c.ISCS_Dd)/zz;
        for P2 = {PA, PB}
            Pm = P2{1};
            Lmeas = Pm(1)*c.ISCS_Tu(1,1)*Cz(1)/c.ISCS_Ty + Pm(2)*c.ISCS_Tu(2,2)*Cz(2)/c.ISCS_Ty;
            T = [T; table(string(nm), NaN, -1, true, abs(1+Lmeas), NaN, NaN, w0, abs(Lmeas), NaN, NaN, NaN, NaN, ...
                 'VariableNames', T.Properties.VariableNames)]; %#ok<AGROW>
        end
    end
end
if ~opt.quiet
disp(T);
fprintf('Requirements (06.12 evening): stable everywhere, mu >= 0.5, delay margin >= 60 ms, w_c <= 4 rad/s, throttle loop crossover 2-3 rad/s, ignition share of |L| at 2*w_c >= 0.7, plus load step test (search_v2).\n');
fprintf('Model: k_zeta x%g dynamic (x%g static), Vm x%g, measurement delay = one revolution + %.0f ms, ignition delay + %g revolution(s).\n', opt.kz_scale, opt.kz_static, opt.vm_scale, 1e3*opt.xd_meas, opt.nrev_ign);
fprintf('Rows with load_W = -1: plant MEASURED on the bench (30.11), two hypotheses per frequency (A: throttle path = model; B: free fit),\n  at w0 = w180 column: mu = |1+L| (need >= 0.7 for both), gain_at_w180 = |L|.\n');
end
if nargout == 0, clear T, end
end

% ---------------------------------------------------------------------------------------------------------------------
function [wc, dm] = crossings(w, L)
% every crossing of |L| = 1; delay margin = min over crossings of (phase left before -180 deg) / frequency
a = abs(L);   i = find(diff(sign(a - 1)) ~= 0);
if isempty(i), wc = NaN; dm = Inf; return, end
wc = w(i(end));
pm = mod(angle(L(i)) + pi, 2*pi);          % extra phase lag (rad, 0...2pi) that would bring L(i) onto -1
dm = min(pm(:) ./ w(i));
end

function wc = lastCross(w, L)
a = abs(L);   i = find(diff(sign(a - 1)) ~= 0);
if isempty(i), wc = 0; else, wc = w(i(end)); end
end

function [L1, LM] = getLin(LM, ws, du, idn, cst, m, opt, cacheFile)
hit = [];
if ~isempty(LM)
    hit = find(abs([LM.omega_target] - ws) < 0.5 & [LM.delta_u_nom] == du & [LM.kz_scale] == opt.kz_scale & [LM.vm_scale] == opt.vm_scale, 1);
end
if ~isempty(hit), L1 = LM(hit); return, end
fprintf('linearizing at %g rad/s, %g degCA (k_zeta x%g, Vm x%g) ...\n', ws, du, opt.kz_scale, opt.vm_scale);
assignin('base', 'constants', cst);   assignin('base', 'limits', m.limits);   assignin('base', 'data', m.data);
L1 = linAt(ws, du, idn, cst, m.limits, m.data);
L1.omega_target = ws;   L1.kz_scale = opt.kz_scale;   L1.vm_scale = opt.vm_scale;
if isempty(LM), LM = L1; else, LM(end+1) = L1; end
save(cacheFile, 'LM');
end

function L = linAt(omega_target, delta_u_nom, ident, constants, limits, data) %#ok<INUSL>
% Linearization of Engine_Plant_Norm at (omega_target, delta_u_nom), same steps as LQGI_run_Jeremie.m / LinNom_bench.m.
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
    [omega_e_nom, mdot_beta_nom, p_m_nom] = ssRun(model, u_alpha_nom);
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
    L = struct('A',A,'B',B,'C',C,'D',D,'omega_e_nom',omega_e_nom,'u_alpha_nom',u_alpha_nom,'delta_u_nom',delta_u_nom, ...
               'p_m_nom',p_m_nom,'Q_nom',Q_nom,'omega_target',NaN,'kz_scale',NaN,'vm_scale',NaN);
end

function [w, mb, pm] = ssRun(model, u)
    in  = Simulink.SimulationInput(model);   in = in.setVariable('u_alpha_nom', u);
    out = sim(in);
    s   = out.logsout.get('omega_e').Values;   w = mean(s.Data(s.Time >= s.Time(end)-10));
    m1  = out.logsout.get('mdot_beta').Values;  mb = mean(m1.Data(m1.Time >= m1.Time(end)-10));
    p1  = out.logsout.get('p_m').Values;        pm = mean(p1.Data(p1.Time >= p1.Time(end)-10));
end

function m = getMain()
main
m = struct('constants',constants, 'limits',limits, 'simcfg',simcfg, 'init',init, 'data',data);
end
