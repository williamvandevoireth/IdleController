function T = check_transients(files)
%CHECK_TRANSIENTS  One-sided return to the reference (requirement of Jeremie, 06.12, 19:18): after a disturbance the speed
% must come back to the reference from one side only, without crossing it and oscillating around it.
% Simulated on the profile of run 0014, first 25 s (load 1150 W at 10 s, load off at 20 s), calibrated model, with
% the HYBRID ignition (static k_zeta x1, fast changes x1.6) and the pessimistic one (x1 everywhere); worst case kept. Printed per controller:
%   w_min   lowest speed after the load step [rad/s]
%   D_on    overshoot ABOVE the reference after the speed came back up (load on)   [rad/s]  (requirement: <= 3)
%   D_off   undershoot BELOW the reference after the speed came back down (load off) [rad/s] (requirement: <= 3)
%   n_cross number of crossings of a +-3 rad/s band around the reference between 10 and 25 s (0 or 1 is one-sided)
%   du_back distance of the ignition to its reserve 3 s after the load [degCA] (requirement: <= 5)
files = string(files);   T = table();
for f = files
    c = load(f);   [~, nm] = fileparts(f);
    r = struct('w_min',Inf, 'D_on',0, 'D_off',0, 'n_cross',0, 'du_back',0, 'stall',false);   wk = [NaN NaN];   jk = NaN;
    for ic = 1:2
        kz = 1;   gd = [1.6 1];   gd = gd(ic);                 % hybrid (dynamic x1.6) and pessimistic (x1)
        R = replay_bench(runs=14, model="Bench_ISCS_Jeremie", plot=false, quiet=true, T_cap=25, kz_scale=kz, ign_dyn=gd, ...
                         vm_scale=0.7723, nrev_ign=1, sigma_ign=3, ctrl=f);
        t = R.t_sim;   w = R.w_sim;   wr = interp1(R.t_meas, R.wref, t, 'previous');   e = w - wr;
        ef = movmean(e, 60);                                        % one revolution: removes the sensor steps
        k1 = t >= 10 & t <= 20;   [wm, i1] = min(w .* k1 + 1e9*~k1);
        k2 = t >= t(i1) & t <= 20;   k3 = t >= 20 & t <= 25;   [~, i3] = max(ef .* k3 - 1e9*~k3);
        k4 = t >= t(i3) & t <= 25;   k5 = t >= 10 & t <= 25;
        s  = sign(ef(k5)) .* (abs(ef(k5)) > 3);   s = s(s ~= 0);   nc = nnz(diff(s) ~= 0);
        kb = t >= 13 & t <= 14;
        wk(ic) = wm;   if ic == 1, jk = R.J; end
        r.w_min = min(r.w_min, wm);   r.D_on = max(r.D_on, max(ef(k2)));   r.D_off = max(r.D_off, max(-ef(k4)));
        r.n_cross = max(r.n_cross, nc);   r.du_back = max(r.du_back, abs(mean(R.du_sim(kb)) - c.ISCS_Tu(2,2)));
        r.stall = r.stall | ~isnan(R.stall_sim);
    end
    T = [T; table(string(nm), r.stall, wk(1), wk(2), r.D_on, r.D_off, r.n_cross, r.du_back, jk, ...
         'VariableNames', {'file','stall','w_min_hyb','w_min_pess','D_on','D_off','n_cross','du_back','J25'})]; %#ok<AGROW>
end
disp(T);
fprintf('Requirements: no stall, w_min >= 79 (L12 in the same test), D_on <= 3, D_off <= 3, n_cross <= 1, du_back <= 5.\n');
end
