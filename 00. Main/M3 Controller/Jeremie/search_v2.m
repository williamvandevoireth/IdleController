function S = search_v2(grid, opt_all)
%SEARCH_V2  Step 4: grid of design_v2 weights, each checked with check_controller (calibrated plant + MEASURED plant)
% and with a simulated load step (1150 W at 10 s, calibrated model).
% Requirements validated by Jeremie on 06.12, 18:22: LOAD STEP without stall, min speed >= 80 rad/s, ignition back within
% 5 degCA of its reserve 3 s after the load; stable everywhere; delay margin >= 60 ms; mu >= 0.45; ignition share of |L| at
% twice the crossover >= 0.5; plant MEASURED on the bench |1+L| >= 0.6, then as high as possible (sorted by it).
% okf = frequency requirements only; ok = okf and load step. search_v2(grid, true) runs the load step for every design.
if nargin < 2, opt_all = false; end   % opt_all = true: run the load step test for every design
if nargin < 1
    grid = struct('r1',[1e-3 3e-3 1e-2 3e-2], 'r2',[0.3 1 3], 'qw',[3 10 30], 'qobs',[1e-3 1e-2]);
end
if ~isfield(grid, 'rate'), grid.rate = true; end     % rate = false: manual LQGI extension (throttle with direct action + integrator)
if ~isfield(grid, 'du'), grid.du = -20; end         % ignition reserve (nominal retard) [degCA]
if ~isfield(grid, 'K1'), grid.K1 = 1; end           % weight of the throttle integrator
if ~isfield(grid, 'P'),  grid.P = 2000; end         % design load [W] (linearized constant-power load)
[R1, R2, QW, QO, RT, DU, KK, PP] = ndgrid(grid.r1, grid.r2, grid.qw, grid.qobs, double(grid.rate), grid.du, grid.K1, grid.P);
tmp = fullfile(tempdir, 'controller_search_v2.mat');
S = table();
fprintf('%d designs ...\n', numel(R1));
for i = 1:numel(R1)
    p = struct('r1',R1(i), 'r2',R2(i), 'qw',QW(i), 'qobs',QO(i), 'rate',logical(RT(i)), 'du',DU(i), 'K1',KK(i), 'P',PP(i));
    try
        c = design_v2(p);   save(tmp, '-struct', 'c');
        T = check_controller(tmp, plot=false, quiet=true);
    catch err
        fprintf('  design %d failed: %s\n', i, err.message);   continue
    end
    mdl = T(T.load_W >= 0, :);   mea = T(T.load_W < 0, :);
    % Requirements validated by Jeremie on 06.12, 18:22 (after every slow-throttle design stalled on the load step):
    %  load step (impérative): no stall, min speed >= 80 rad/s; ignition back within 5 degCA of its reserve 3 s after;
    %  stable everywhere, delay margin >= 60 ms, mu >= 0.45 (model); ignition first: share of |L| at 2*w_c >= 0.5;
    %  plant MEASURED on the bench: |1+L| >= 0.6 (L12: 0.45-0.60, G: 0.08-0.43), then the highest possible.
    mdlL = mdl(mdl.load_W > 0 & mdl.omega < 120, :);
    row = table(KK(i), PP(i), DU(i), RT(i), R1(i), R2(i), QW(i), QO(i), all(mdl.stable), min(mdl.mu), min(mdl.delay_margin_ms), max(mdl.w_c), ...
                min(mdlL.w_c_throttle), max(mdlL.w_c_throttle), min(mdl.ign_share_2wc), min(mea.mu), max(mea.gain_at_w180), ...
                'VariableNames', {'K1','P','du','rate','r1','r2','qw','qobs','stable','mu','dm_ms','wc','wthr_min','wthr_max','ign2wc','mu_meas','L_meas'});
    % controller alone, normalized (as William's rename_controllers / the reading of the assistant): highest frequency
    % where each output channel has gain 1; requirement th < ig (throttle slower than ignition in that reading too)
    [row.th, row.ig] = ctrlXo(c);
    row.okf = row.stable & row.mu >= 0.5 & row.dm_ms >= 60 & row.wc <= 4 & row.ign2wc >= 0.5 & row.mu_meas >= 0.6 & row.th < row.ig;
    % load step test (calibrated model, profile of run 0014, first 25 s: load 1150 W at 10 s)
    row.J25 = NaN;   row.w_hyb = NaN;   row.w_pess = NaN;   row.w_min = NaN;   row.du_back = NaN;   row.ok = false;
    if row.okf || opt_all
        % worst case of two ignition calibrations: k_zeta x1.6 (fits the oscillations) and x1 (fits the static means; the
        % Simulink model applies k_zeta also statically, so x1.6 overstates the torque reserve at large retard)
        wm = Inf;   db = 0;   stalled = false;
        for gd = [1.6 1]                                   % hybrid ignition (dynamic x1.6, static x1) and pessimistic
            kzs = 1;
            R = replay_bench(runs=14, model="Bench_ISCS_Jeremie", plot=false, quiet=true, T_cap=25, kz_scale=kzs, ign_dyn=gd, ...
                             vm_scale=0.7723, nrev_ign=1, sigma_ign=3, ctrl=tmp);
            k1 = R.t_sim >= 10 & R.t_sim <= 20;   k2 = R.t_sim >= 13 & R.t_sim <= 14;
            if gd == 1.6, row.J25 = R.J; end
            if gd == 1.6, row.w_hyb = min(R.w_sim(k1)); else, row.w_pess = min(R.w_sim(k1)); end
            wm = min(wm, min(R.w_sim(k1)));   stalled = stalled | ~isnan(R.stall_sim);
            db = max(db, abs(mean(R.du_sim(k2)) - c.ISCS_Tu(2,2)));       % ignition 3 s after the load, distance to its reserve
        end
        row.w_min = wm;   row.du_back = db;   if stalled, row.du_back = NaN; end
        row.ok = row.okf & ~stalled & row.w_min >= 80 & row.du_back <= 5;
    end
    S = [S; row]; %#ok<AGROW>
end
S = sortrows(S, {'ok','okf','mu_meas'}, {'descend','descend','descend'});
fprintf('\n%d of %d designs meet every requirement. Best first:\n', nnz(S.ok), height(S));
disp(S(1:min(15,height(S)), :));
end

function [th, ig] = ctrlXo(c)
% same as highest0dB in _Testing/rename_controllers.m (William)
Ts = 1e-3;   w = logspace(-2, log10(0.999*pi/Ts), 4000);
N  = squeeze(freqresp(ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Cd, c.ISCS_Dd, Ts), w));
th = hx(N(1,:), w);   ig = hx(N(2,:), w);
end
function wx = hx(g, w)
i = find(abs(g) >= 1, 1, 'last');   if isempty(i), wx = 0; else, wx = w(i); end
end
