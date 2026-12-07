function S = eval_profiles(c, E, seeds, opt)
%EVAL_PROFILES  Controller c on generated profiles (gen_profile seeds), calibrated model E.mdl (options override).
%   S.J, S.J_track, S.J_act, S.osc, S.rmse, S.wmin, S.stall(0/1): 1 x numel(seeds).
%   S.score = mean(J) + 60*mean(osc) + 3000*mean(stall) + 40*mean(max(0, 60 - wmin))   (lower = better)
%   (J = competition cost from 15 s, osc = rms of the oscillation around the 1 s mean speed; stall counts as a failed profile)
arguments
    c struct
    E struct
    seeds (1,:) double
    opt.kz (1,1) double = NaN
    opt.nrev (1,1) double = NaN
    opt.theta_scale (1,1) double = NaN
    opt.sigma (1,1) double = NaN
    opt.sseed (1,1) double = 1
    opt.keep (1,1) logical = false
end
m = E.mdl;
if isnan(opt.kz), opt.kz = m.kz; end
if isnan(opt.nrev), opt.nrev = m.nrev; end
if isnan(opt.theta_scale), opt.theta_scale = m.theta_scale; end
if isnan(opt.sigma), opt.sigma = m.sigma; end
n = numel(seeds);   f = {'J','J_track','J_act','osc','rmse','wmin'};
for k = 1:numel(f), S.(f{k}) = zeros(1,n); end
S.stall = zeros(1,n);   S.R = cell(1,n);
for i = 1:n
    P = gen_profile(seeds(i));
    for attempt = 1:4                                   % Google Drive may fail a read for a moment: retry
        try
            r = replay_profile(c, P, kz=opt.kz, nrev=opt.nrev, theta_scale=opt.theta_scale, vm_scale=m.vm_scale, sigma=opt.sigma, seed=opt.sseed + seeds(i));
            break
        catch err
            if attempt == 4 || ~contains(err.message, 'Unable to'), rethrow(err); end
            pause(10);
        end
    end
    for k = 1:numel(f), S.(f{k})(i) = r.(f{k}); end
    S.stall(i) = ~isnan(r.stall);
    if opt.keep, S.R{i} = r; end
end
if numel(Simulink.sdi.getAllRunIDs) > 200, Simulink.sdi.clear; end
S.score = mean(S.J) + 60*mean(S.osc) + 3000*mean(S.stall) + 40*mean(max(0, 60 - S.wmin));
end
