%% plot_results3011.m  -  one figure per test-bench run of 2026-11-30 (ctrltest_0010 ... ctrltest_0014)
% Run it from anywhere (press Run). For every run it draws four panels on a common time axis:
%   1  omega_e (measured) and omega_e_desired, with the 50 rad/s stall limit
%   2  throttle u_alpha                         3  ignition retard du_ign (nominal value of the controller dotted)
%   4  electrical load P_l and load switch u_l
% and saves plots/run00NN_ctrlXX.png. It also prints a summary table and writes plots/summary_results3011.csv.
%
% Needs only run_info.m (same folder) and the ctrltest_00NN.mat / controllerXX.mat files of this folder.
% No cost J is computed on purpose: the recorded u_alpha is the measured throttle and carries sensor noise, so the
% integral of |du_alpha/dt| would be dominated by noise and not comparable with the simulated J of SESSION_PLAN.md.

%% ---------------- settings ----------------
saveFigs   = true;     % write PNGs to plots/
stallLimit = 50;       % rad/s, below this the engine counts as stalled (same limit as the simulation bench)
tSkip      = 3;        % s, ignore the start-up transient when computing the error statistics
jitterWin  = 100;      % samples (= 0.1 s at 1 kHz) of the moving mean used to estimate throttle jitter

%% ---------------- paths ----------------
here   = fileparts(mfilename('fullpath'));
outDir = fullfile(here, 'plots');
if saveFigs && ~isfolder(outDir), mkdir(outDir); end
T = run_info();
nR = height(T);

%% ---------------- loop over runs ----------------
S = struct('run',{},'controller',{},'T_end',{},'t_load_on',{},'t_stall',{},'w_min',{},'rmse',{},'mae',{},'jitter',{});
for k = 1:nR
    L = load(fullfile(here, T.file(k)), 'meas');  meas = L.meas;
    t   = meas.time(:);
    om  = getSig(meas.omega_e);          wr = getSig(meas.omega_e_desired);
    ua  = getSig(meas.u_alpha);          du = getSig(meas.du_ign);
    Pl  = getSig(meas.P_l);              ul = getSig(meas.u_l);

    % --- numbers
    iLoad  = find(ul > 0.5, 1, 'first');         tLoad  = tern(isempty(iLoad), NaN, t(iLoad));
    iStall = find(t > tSkip & om < stallLimit, 1, 'first');
    tStall = tern(isempty(iStall), NaN, t(iStall));
    iEnd   = tern(isempty(iStall), numel(t), iStall);   % statistics up to the stall
    w      = t >= tSkip & (1:numel(t))' <= iEnd;
    e      = om(w) - wr(w);
    jit    = ua - movmean(ua, jitterWin);
    S(k) = struct('run',T.run(k),'controller',T.controller(k),'T_end',t(end),'t_load_on',tLoad,'t_stall',tStall, ...
                  'w_min',min(om(t >= tSkip)),'rmse',sqrt(mean(e.^2)),'mae',mean(abs(e)),'jitter',sqrt(mean(jit(w).^2)));

    % --- figure
    fig = figure('Name', sprintf('run %04d', T.run(k)), 'NumberTitle', 'off', 'Position', [60 60 1000 900]);
    tl  = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('ctrltest\\_%04d  -  controller%d  (\\Deltau_{\\zeta,nom} = %g °CA, \\omega_{nom} = %g rad/s)', ...
          T.run(k), T.controller(k), T.Tu_i(k), T.Ty(k)));

    ax(1) = nexttile(tl);  plot(t, om, 'LineWidth', 1.2); hold on; plot(t, wr, '--', 'LineWidth', 1.2);
    yline(stallLimit, ':r', 'stall limit'); grid on; ylabel('\omega_e [rad/s]'); legend('measured', 'reference', 'Location', 'best');
    if ~isnan(tStall), xline(tStall, ':r'); end

    ax(2) = nexttile(tl);  plot(t, ua, 'LineWidth', 0.8); grid on; ylabel('u_\alpha [%]');

    ax(3) = nexttile(tl);  plot(t, du, 'LineWidth', 0.8); hold on; yline(T.Tu_i(k), ':k', '\Deltau_{nom}');
    grid on; ylabel('\Deltau_\zeta [°CA]');

    ax(4) = nexttile(tl);  yyaxis left;  plot(t, Pl/1e3, 'LineWidth', 0.8); ylabel('P_l [kW]');
    yyaxis right; stairs(t, ul, 'LineWidth', 1.0); ylabel('u_l [-]'); ylim([-0.1 1.4]); grid on; xlabel('t [s]');

    linkaxes(ax, 'x');  xlim(ax(1), [0 t(end)]);
    if saveFigs
        exportgraphics(fig, fullfile(outDir, sprintf('run%04d_ctrl%d.png', T.run(k), T.controller(k))), 'Resolution', 150);
    end
end

%% ---------------- summary ----------------
Sum = struct2table(S);
Sum.Properties.VariableNames = {'run','controller','T_end_s','load_on_s','stall_s','w_min_rad_s','rmse_rad_s','mae_rad_s','throttle_jitter_pct'};
disp(Sum);
fprintf('Error statistics: from t = %g s up to the stall (or the end of the run); jitter = RMS of u_alpha minus a %d-sample moving mean.\n', tSkip, jitterWin);
if saveFigs
    writetable(Sum, fullfile(outDir, 'summary_results3011.csv'));
    fprintf('Wrote %d figures and summary_results3011.csv to %s\n', nR, outDir);
end

%% ---------------- helpers ----------------
function y = getSig(s)
    if isstruct(s) && isfield(s, 'signals'), y = s.signals.values; else, y = s; end
    y = double(y(:));
end
function v = tern(c, a, b)
    if c, v = a; else, v = b; end
end
