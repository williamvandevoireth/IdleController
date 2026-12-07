function S = eval_nonlinear(c, E, opt)
%EVAL_NONLINEAR  Cost J of a controller on the recorded bench profiles of 30.11, simulated on the calibrated nonlinear bench model.
%   Uses Jeremie's replay_bench (Bench_ISCS_Jeremie, read-only): each of the 5 runs is simulated with the recorded reference, load, ambient
%   data and bench noise; controller = the discrete matrices of c. Model options: opt.kz (dynamic ignition gain factor, 1 = new identification),
%   opt.vm, ignition delay 1 revolution, combustion scatter 3 degCA (random sequence set by opt.seed).
%   J = tracking (0.2*kmax^2.5*int|w - w_ref|, from 15 s) + throttle activity (sum |d u_alpha|), as in replay_bench / test_controller.
%   S.J (per run x variant), S.stall (simulated stall flags), S.score = mean J + penalty per stall.
arguments
    c struct
    E struct
    opt.kz   (1,:) double = 1
    opt.vm   (1,1) double = 1
    opt.seed (1,:) double = 1
    opt.runs (1,:) double = [10 11 12 13 14]
    opt.penalty (1,1) double = 2000
    opt.T_cap (1,1) double = Inf
end
f = fullfile(tempdir, sprintf('ctrl_eval_%d.mat', feature('getpid')));
save(f, '-struct', 'c', 'ISCS_Ad','ISCS_Bd','ISCS_Cd','ISCS_Dd','ISCS_Tu','ISCS_Ty');
J = zeros(numel(opt.runs), numel(opt.kz)*numel(opt.seed));   stall = J;   Jt = J;   Ja = J;   v = 0;
for kz = opt.kz
  for sd = opt.seed
    v = v + 1;
    R = replay_bench(runs=opt.runs, model="Bench_ISCS_Jeremie", ctrl=string(f), kz_scale=kz, vm_scale=opt.vm, nrev_ign=1, ...
                     sigma_ign=3, seed=sd, plot=false, quiet=true, T_cap=opt.T_cap);
    for i = 1:numel(R), J(i,v) = R(i).J;  Jt(i,v) = R(i).J_track;  Ja(i,v) = R(i).J_act;  stall(i,v) = ~isnan(R(i).stall_sim); end
  end
end
S.J = J;   S.J_track = Jt;   S.J_act = Ja;   S.stall = stall;   S.R = R;
S.score = mean(J(:)) + opt.penalty*mean(stall(:));
end
