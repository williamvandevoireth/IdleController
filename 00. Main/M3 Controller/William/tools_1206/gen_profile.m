function P = gen_profile(seed)
%GEN_PROFILE  Random speed reference + load profile with the structure and difficulty of the last bench session (30.11, run 13):
%   120 s at 1 ms; starts at 104.7 rad/s; 5-7 reference segments of 10-25 s with levels in 84..210 rad/s, changed by a step or
%   by a ramp (4-12 rad/s per s); two load pulses of 10 s (+-1 s) at 1150 W (0.4 s linear rise, instant drop), placed where the
%   reference stays >= 100 rad/s (a load step below ~85-90 rad/s stalls every controller, see README), at least 10 s apart.
%   The same seed always gives the same profile; different seeds give new profiles (never the 30.11 profile itself).
%   P.t, P.wref, P.Pl (W), P.seed, P.t_load = [on off; on off], P.levels
s = RandStream('mt19937ar', 'Seed', 7919*seed + 13);
rand(s, 2000, 1);                                                % warm-up (the first draws of a Mersenne twister with a small seed are poorly mixed)
T = 120;  t = (0:1e-3:T).';  N = numel(t);
nSeg = 5 + randi(s, 3) - 1;                                     % 5..7 segments
dur = 10 + 15*rand(s, nSeg, 1);   dur = dur/sum(dur)*T;          % 10-25 s, sum = 120 s
lev = 84 + (210 - 84)*rand(s, nSeg, 1);   lev(1) = 104.7;
lev = min(210, max(84, lev));
tb = [0; cumsum(dur)];   wref = lev(1)*ones(N,1);
for k = 2:nSeg
    d = lev(k) - lev(k-1);   t0 = tb(k);
    if rand(s) < 0.5, tr = 0.05; else, tr = abs(d)/(4 + 8*rand(s)); end   % step or ramp
    i0 = t >= t0;   wref(i0) = lev(k-1) + d*min(1, (t(i0) - t0)/tr);
end
% load pulses at reference >= 100 rad/s
Pl = zeros(N,1);   tl = zeros(2,2);   ok = false(2,1);   Pon = 1150;   rise = 0.4;
for p = 1:2
    for tries = 1:200
        if p == 1, on = 5 + 30*rand(s); else, on = max(tl(1,2) + 10, 40) + 55*rand(s); end
        off = on + 9 + 2*rand(s);
        if off > T - 2, continue, end
        k = t >= on - 1 & t <= off + 1;
        if all(wref(k) >= 100) && (p == 1 || on >= tl(1,2) + 10), tl(p,:) = [on off];  ok(p) = true;  break, end
    end
    if ok(p), k = t >= tl(p,1) & t < tl(p,2);   Pl(k) = Pon*min(1, (t(k) - tl(p,1))/rise); end
end
P = struct('t', t, 'wref', wref, 'Pl', Pl, 'seed', seed, 't_load', tl(ok,:), 'levels', lev.', 'T', T);
end
