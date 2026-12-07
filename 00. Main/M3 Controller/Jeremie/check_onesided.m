function T = check_onesided(files, names, ign_dyn)
%CHECK_ONESIDED  Requirement of Jeremie (06.12): after every disturbance the speed comes back to the reference FROM ONE
% SIDE, without crossing it and oscillating around it. Full profile of run 0014 (120 s), calibrated model, HYBRID ignition
% (static k_zeta x1, fast changes x ign_dyn, default 1.6), combustion scatter 3 degCA.
% Per event window, on the speed error e = omega - omega_ref averaged over one revolution (60 ms, removes the sensor steps):
%   side  = side of the reference where the speed is after the event (-1 below, +1 above, the side of the largest excursion)
%   opp   = largest excursion on the OTHER side [rad/s] after the speed first came back to the reference
%   ncr   = number of crossings of the +-3 rad/s band (from one side to the other); 0 = one-sided return
% Requirement (proposed): opp <= 3 rad/s and ncr = 0 in every window. The +-3 rad/s band covers the noise of the model.
if nargin < 2 || isempty(names), names = string(files); end
if nargin < 3, ign_dyn = 1.6; end
win = [10 20; 20 30; 30 40; 40 50; 50 60; 60 90; 90 120];
wn  = ["load on 10s","load off 20s","step up 30s","load on 40s","load off 50s","ramp down 60s","ramp up 90s"];
files = string(files);   names = string(names);   T = table();
for i = 1:numel(files)
    R = replay_bench(runs=14, model="Bench_ISCS_Jeremie", plot=false, quiet=true, T_cap=120, kz_scale=1, ign_dyn=ign_dyn, ...
                     vm_scale=0.7723, nrev_ign=1, sigma_ign=3, ctrl=files(i));
    t = R.t_sim;   wr = interp1(R.t_meas, R.wref, t, 'previous');   e = movmean(R.w_sim - wr, 60);
    for k = 1:size(win,1)
        m = t >= win(k,1) & t < win(k,2);   ek = e(m);
        [~, j] = max(abs(ek));   sd = sign(ek(j));                         % main side of the excursion
        back = find(sd*ek <= 3, 1);                                        % first return into the band
        if isempty(back), opp = 0; else, opp = max([0; -sd*ek(back:end)]); end
        s = sign(ek) .* (abs(ek) > 3);   s = s(s ~= 0);   ncr = nnz(diff(s) ~= 0);
        T = [T; table(names(i), wn(k), sd, max(abs(ek)), opp, ncr, isnan(R.stall_sim), ...
             'VariableNames', {'controller','event','side','max_dev','opp','ncr','no_stall'})]; %#ok<AGROW>
    end
end
disp(T);
fprintf('One-sided return: opp <= 3 rad/s and ncr = 0. side = -1: below the reference, +1: above.\n');
end
