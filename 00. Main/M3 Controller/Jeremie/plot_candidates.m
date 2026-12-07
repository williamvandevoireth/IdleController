function plot_candidates(files, names, cals, T_cap)
%PLOT_CANDIDATES  For each controller file: speed with its reference, throttle with its nominal opening and ignition with
% its nominal reserve, versus time, on the profile of run 0014 (calibrated model, load 1150 W 10-20 s and 40-50 s).
% One figure per controller and per calibration row [kz_scale ign_dyn]: default [1 1.6] = HYBRID (static k_zeta x1 from the
% static means, ignition gain x1.6 on fast changes from the oscillations) and [1 1] (pessimistic: no dynamic x1.6).
% Figures saved as PNG in ~/Desktop/temp (plot_<name>_kz<..>_dyn<..>.png).
% Example: plot_candidates(["cand_K1.mat","cand_T35.mat"], ["K1","T35"])
if nargin < 2 || isempty(names), [~, names] = arrayfun(@(f) fileparts(f), string(files), 'UniformOutput', false); names = string(names); end
if nargin < 3 || isempty(cals), cals = [1 1.6; 1 1]; end
if nargin < 4, T_cap = 120; end
here = fileparts(mfilename('fullpath'));   files = string(files);   names = string(names);
for i = 1:numel(files)
    c = load(files(i));
    for ic = 1:size(cals,1)
        kz = cals(ic,1);   gd = cals(ic,2);
        R = replay_bench(runs=14, model="Bench_ISCS_Jeremie", plot=false, quiet=true, T_cap=T_cap, kz_scale=kz, ign_dyn=gd, ...
                         vm_scale=0.7723, nrev_ign=1, sigma_ign=3, ctrl=files(i));
        t = R.t_sim;   wr = interp1(R.t_meas, R.wref, t, 'previous');   Pl = interp1(R.t_meas, R.P_sim, t, 'previous');
        f = figure('Name', sprintf('%s, k_zeta x%g, ign_dyn %g', names(i), kz, gd), 'Position', [100 100 1100 750]);   clf
        ax1 = subplot(3,1,1);   plot(t, wr, 'k--', t, R.w_sim, 'b', 'LineWidth', 1);   grid on;   ylabel('\omega_e [rad/s]');
        yline(50, 'r:', 'stall');   ylim([40 max(220, max(R.w_sim)+10)]);
        yyaxis right;   plot(t, Pl, 'Color', [0.6 0.6 0.6]);   ylabel('P_l [W]');   ylim([0 4000]);
        legend('reference', 'speed', 'stall limit', 'load', 'Location', 'northwest');
        st = 'no stall';   if ~isnan(R.stall_sim), st = sprintf('STALL at %.1f s', R.stall_sim); end
        title(sprintf('%s  (k_\\zeta x%g, dyn x%g, %s, min speed %.0f rad/s, J = %.0f)', names(i), kz, gd, st, R.w_min, R.J));
        ax2 = subplot(3,1,2);   plot(t, R.ua_sim, 'b', 'LineWidth', 1);   yline(c.ISCS_Tu(1,1), 'k--', 'nominal');
        grid on;   ylabel('u_\alpha [%]');   ylim([-0.5 8]);
        ax3 = subplot(3,1,3);   plot(t, R.du_sim, 'b', 'LineWidth', 1);   yline(c.ISCS_Tu(2,2), 'k--', 'nominal reserve');
        yline(-50, 'r:', 'ECU limit');   yline(0, 'r:', 'TDC');   grid on;   ylabel('\Delta u_\zeta [degCA]');   xlabel('t [s]');   ylim([-55 5]);
        linkaxes([ax1 ax2 ax3], 'x');   xlim([0 T_cap]);
        save_fig_temp(f, sprintf('plot_%s_kz%g_dyn%g', names(i), kz, gd));
    end
end
end
