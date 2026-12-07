function A = rules_refine(E, opt)
%RULES_REFINE  Local Nelder-Mead refinement (fminsearch) of the best archive entries on the ctrl_rules violation
%   (and, once compliant, on a margin bonus: f = viol - 0.2*min(mu - 0.5, 0.1) so the search moves inside the feasible set).
%   Every evaluated point is appended to the archive.  opt.k = number of start points, opt.iter = iterations per start.
arguments
    E struct
    opt.file (1,1) string
    opt.k (1,1) double = 4
    opt.iter (1,1) double = 60
    opt.tmax (1,1) double = 280
    opt.dl (1,1) logical = false
end
A = load(opt.file).A;   [~, o] = sort([A.viol]);   starts = o(1:opt.k);   t0 = tic;
lo = [-3 -3 -1 -9  0.3 -45  65    0];   hi = [2 2 3 -1 12 -8 140 1500];
for s = starts
    if toc(t0) > opt.tmax, break, end
    x0 = A(s).x;   sc = (hi - lo);
    f = @(z) obj(lo + z.*sc);
    zb = fminsearch(f, (x0 - lo)./sc, optimset('MaxIter', opt.iter, 'MaxFunEvals', opt.iter*2, 'Display','off', 'TolX',1e-4, 'TolFun',1e-4));
end
save(opt.file, 'A');
ok = [A.viol] == 0;
fprintf('rules_refine: archive %d, compliant %d, best viol %.3f, best mu among compliant %.3f\n', numel(A), sum(ok), min([A.viol]), max([A(ok).mu -Inf]));

    function f = obj(x)
        if toc(t0) > opt.tmax || any(x < lo | x > hi), f = 1e3; return, end
        a = A(1);   a.x = x;   a.time = string(datetime('now'));
        p = struct('r1',10^x(1), 'r2',10^x(2), 'qw',10^x(3), 'qobs',10^x(4), 'K1',x(5), 'du',x(6), 'w',x(7), 'P',x(8), 'dl',opt.dl);   a.p = p;
        try
            c = design_lqgi(p, E);   r = ctrl_rules(c, E);
        catch
            f = 1e3; return
        end
        a.c = rmfield(c, 'p');
        for fn = ["viol","v","n_unst","mu","wc","wc105","ratio","th","ig","KI"], a.(fn) = r.(fn); end
        for fn = ["J12","J13","Jt13","Ja13","stall","wmin","clip0"], a.(fn) = NaN; end
        a.score = Inf;
        A(end+1) = a;
        f = r.viol - 0.2*min(max(r.mu - 0.5, 0), 0.1)*(r.viol == 0);
    end
end
