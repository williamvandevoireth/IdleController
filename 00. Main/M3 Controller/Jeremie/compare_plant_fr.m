function compare_plant_fr(opt)
%COMPARE_PLANT_FR  Step 2d: plant frequency response of the model vs the one MEASURED on the bench (30.11).
% Measured: from bench_freqresp_3011.mat (complex amplitudes of speed W, throttle position U, ignition D at the oscillation
% frequency of 21 segments of the 5 runs), least squares  W = P_alpha*U + P_zeta*D  in two groups: 84-110 rad/s (w0 ~10.8)
% and 126-160 rad/s (w0 ~15.5).
% Model: Engine_Plant_Norm linearized at 105 / 157 rad/s, -30 degCA (13 of the 21 segments are at -28...-32 degCA), in
% physical units, times the throttle actuator identified from data (30 ms delay + 60 ms lag, throttle path only) and the
% speed sensor (mean over one revolution + hold ~ delay of one revolution, both paths), for each calibration candidate.
% Goal: choose kz_scale / vm_scale so that gain AND phase of BOTH paths match. First call: ~6 min (8 linearizations, cached).
arguments
    opt.kz (1,:) double = [1 1.5 2 2.5]
    opt.vm (1,:) double = [1 0.6]
    opt.du (1,1) double = -30
    opt.thr_delay (1,1) double = 0.030
    opt.thr_tau   (1,1) double = 0.060
end
here = fileparts(mfilename('fullpath'));
F = load(fullfile(here, 'bench_freqresp_3011.mat'));
grp = {F.omega_mean < 115, F.omega_mean > 115};   ws = [105 157];
fprintf('\n%-22s | %-34s | %-34s\n', '', 'throttle path P_alpha [rad/s per %]', 'ignition path P_zeta [rad/s per degCA]');
for g = 1:2
    k = grp{g}(:);   U = F.U(:);   D = F.D(:);   W = F.W(:);   w0v = F.w0(:);
    A = [U(k) D(k)];   y = W(k);   P = A\y;   w0 = mean(w0v(k));
    fprintf('\n--- %g rad/s (w0 = %.1f rad/s) ---\n', ws(g), w0);
    fprintf('%-22s | %8.2f @ %5.0f deg                 | %8.3f @ %5.0f deg\n', 'MEASURED', abs(P(1)), rad2deg(angle(P(1))), abs(P(2)), rad2deg(angle(P(2))));
    for kz = opt.kz
        for vm = opt.vm
            L = lin_cal(ws(g), opt.du, kz, vm);
            s = 1j*w0;   [Tb, Ab] = balance(L.A);   Bb = Tb\L.B;   Cb = L.C*Tb;      % the raw linmod model is badly scaled
            Pn = Cb*((s*eye(size(Ab,1)) - Ab)\Bb) + L.D;
            sens = exp(-s*2*pi/L.omega_e_nom);   act = exp(-s*opt.thr_delay)/(1 + s*opt.thr_tau);
            Pa = Pn(1)*L.omega_e_nom/L.u_alpha_nom*act*sens;   Pz = Pn(2)*L.omega_e_nom/L.delta_u_nom*sens;
            fprintf('%-22s | %8.2f @ %5.0f deg (x%4.2f, %+4.0f)| %8.3f @ %5.0f deg (x%4.2f, %+4.0f)\n', sprintf('model kz x%g Vm x%g', kz, vm), ...
                abs(Pa), rad2deg(angle(Pa)), abs(Pa)/abs(P(1)), rad2deg(angle(Pa/P(1))), abs(Pz), rad2deg(angle(Pz)), abs(Pz)/abs(P(2)), rad2deg(angle(Pz/P(2))));
        end
    end
end
fprintf('\n(xR, +D) = model gain / measured gain and model phase - measured phase. Target: x1.00, +0 on both paths.\n');
end
