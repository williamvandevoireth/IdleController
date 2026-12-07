function S = eval_nonlinear(c, E, opt)
%EVAL_NONLINEAR  Cost J of a controller on the recorded bench profiles of 30.11, simulated on Jeremie's calibrated bench model.
%   Uses Jeremie's replay_bench (Bench_ISCS_Jeremie, read-only): each run is simulated with the recorded reference, load, ambient
%   data and bench noise; controller = the discrete matrices of c. Model = E.mdl unless overridden (kz, nrev, theta_scale, sigma).
%   J = tracking (0.2*kmax^2.5*int|w - w_ref|, from 15 s) + throttle activity (sum |d u_alpha|), as in replay_bench / test_controller.
%   S.J, S.J_track, S.J_act, S.stall: runs x seeds.  S.score = mean J + penalty * fraction of stalled simulations.
arguments
    c struct
    E struct
    opt.kz    (1,1) double = NaN
    opt.nrev  (1,1) double = NaN
    opt.theta_scale (1,1) double = NaN
    opt.sigma (1,1) double = NaN
    opt.seed  (1,:) double = 1
    opt.runs  (1,:) double = [10 11 12 13 14]
    opt.penalty (1,1) double = 3000
    opt.T_cap (1,1) double = Inf
end
m = E.mdl;
if isnan(opt.kz), opt.kz = m.kz; end
if isnan(opt.nrev), opt.nrev = m.nrev; end
if isnan(opt.theta_scale), opt.theta_scale = m.theta_scale; end
if isnan(opt.sigma), opt.sigma = m.sigma; end
f = fullfile(tempdir, sprintf('ctrl_eval_%d.mat', feature('getpid')));
save(f, '-struct', 'c', 'ISCS_Ad','ISCS_Bd','ISCS_Cd','ISCS_Dd','ISCS_Tu','ISCS_Ty');
n = numel(opt.runs);   J = zeros(n, numel(opt.seed));   stall = J;   Jt = J;   Ja = J;
for s = 1:numel(opt.seed)
    for attempt = 1:4                % Google Drive sometimes fails a file read for a moment (06.12, 23:05): retry
        try
            R = replay_bench(runs=opt.runs, model="Bench_ISCS_Jeremie", ctrl=string(f), kz_scale=opt.kz, vm_scale=m.vm_scale, ...
                             theta_scale=opt.theta_scale, nrev_ign=opt.nrev, sigma_ign=opt.sigma, seed=opt.seed(s), plot=false, quiet=true, T_cap=opt.T_cap);
            break
        catch err
            if attempt == 4 || ~contains(err.message, 'Unable to'), rethrow(err); end
            pause(10);
        end
    end
    for i = 1:n, J(i,s) = R(i).J;  Jt(i,s) = R(i).J_track;  Ja(i,s) = R(i).J_act;  stall(i,s) = ~isnan(R(i).stall_sim); end
end
S.J = J;   S.J_track = Jt;   S.J_act = Ja;   S.stall = stall;   S.R = R;
S.score = mean(J(:)) + opt.penalty*mean(stall(:));
% every simulation is logged in the Simulation Data Inspector; ~9000 runs filled the disk (9.2 GB .dmr temp file, 06.12, 23:05)
if numel(Simulink.sdi.getAllRunIDs) > 200, Simulink.sdi.clear; end
end
