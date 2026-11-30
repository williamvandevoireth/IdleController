function s = comp_scen(E, mk, seed, nscale, nshift, du_min, ident, lagd, tau, w_low, P_on)
% random profile, same generator as test_controller "comp" / robust_test
t = mk.t;  N = numel(t);
wref = nan(N,1);  ul = zeros(N,1);
rng(seed);
tk = 5;  while tk < t(end), wref(t >= tk) = max(w_low, 70+130*rand);  tk = tk + 8 + 7*rand; end
tk = 16 + 6*rand;  while tk < t(end), d = 4+8*rand;  ul(t>=tk & t<tk+d) = 1;  tk = tk+d+4+8*rand; end
s = struct('wref',wref, 'load',P_on*ul, 'noise',nscale*circshift(mk.noise0,nshift), 'du_min',du_min, ...
           'ident',ident, 'lagd',lagd, 'lagtau',tau, 'nend',round(floor(t(end))/1e-3)+1, 'kz',E.k.k_zeta);
end
