function plot_onesided(files, names, ign_dyn)
%PLOT_ONESIDED  Pictures of the one-sided-return requirement (see check_onesided): for each controller, speed and reference
% over the 120 s profile (events marked), speed error averaged over one revolution with the +-3 rad/s band, and zooms on
% the four load events. HYBRID ignition (static k_zeta x1, fast changes x ign_dyn, default 1.6). Saved in ~/Desktop/temp.
if nargin < 3, ign_dyn = 1.6; end
ev = [10 20 30 40 50 60 90];   evn = ["load on","load off","step","load on","load off","ramp","ramp"];
zw = [9 17; 19 27; 39 47; 49 57];   zn = ["load on 10 s","load off 20 s","load on 40 s","load off 50 s"];
files = string(files);   names = string(names);
for i = 1:numel(files)
    R = replay_bench(runs=14, model="Bench_ISCS_Jeremie", plot=false, quiet=true, T_cap=120, kz_scale=1, ign_dyn=ign_dyn, ...
                     vm_scale=0.7723, nrev_ign=1, sigma_ign=3, ctrl=files(i));
    t = R.t_sim;   wr = interp1(R.t_meas, R.wref, t, 'previous');   e = movmean(R.w_sim - wr, 60);
    Pl = interp1(R.t_meas, R.P_sim, t, 'previous');
    f = figure('Name', names(i), 'Position', [50 50 1400 900]);   clf
    subplot(3,4,1:4);   plot(t, wr, 'k--', t, R.w_sim, 'b');   hold on;   grid on;   ylabel('\omega_e [rad/s]');
    for k = 1:numel(ev), xline(ev(k), ':', evn(k), 'LabelVerticalAlignment', 'bottom'); end
    yyaxis right;   plot(t, Pl, 'Color', [0.6 0.6 0.6]);   ylabel('P_l [W]');   ylim([0 4000]);
    st = 'no stall';   if ~isnan(R.stall_sim), st = sprintf('STALL at %.1f s', R.stall_sim); end
    title(sprintf('%s: speed and reference (hybrid ignition x%g, %s)', names(i), ign_dyn, st));
    subplot(3,4,5:8);   plot(t, e, 'b');   hold on;   grid on;
    yline(3, 'r--');   yline(-3, 'r--');   yline(0, 'k-');   ylim([-40 40]);
    for k = 1:numel(ev), xline(ev(k), ':'); end
    ylabel('\omega_e - \omega_{ref} [rad/s]');   xlabel('t [s]');
    title('speed error (mean over one revolution), red: \pm3 rad/s band (above 0 = speed above the reference)');
    for k = 1:4
        subplot(3,4,8+k);   m = t >= zw(k,1) & t <= zw(k,2);
        plot(t(m), e(m), 'b');   hold on;   grid on;   yline(3, 'r--');   yline(-3, 'r--');   yline(0, 'k-');
        xlim(zw(k,:));   ylim([-50 30]);   title(zn(k));   xlabel('t [s]');
        if k == 1, ylabel('error [rad/s]'); end
    end
    save_fig_temp(f, sprintf('onesided_%s', names(i)));
end
end
