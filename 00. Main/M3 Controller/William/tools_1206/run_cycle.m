function msg = run_cycle(E, cyc, tmax, wopt)
%RUN_CYCLE  One search round in its own region + at most one delivery (class A: design model with +1 ignition revolution).
%   Class B (design on +2 revolutions) found no design meeting the hard rules (cycle 2, 577 candidates), so it is not used.
%   Each cycle searches a different window of design speed / nominal retard so that the delivered controllers are different designs.
%   Training profiles are new every cycle (seeds 10*cyc+1..3); the hold-out seeds of deliver_next (1001-1006) are never trained on.
if nargin < 3, tmax = 420; end
Simulink.sdi.clear;
Ec = E;   Ec.mdl.nrev = 1;   f = string(fullfile(E.here, 'prof_A.mat'));
W = [75 85 -36 -28; 85 95 -40 -34; 92 100 -42 -37; 95 105 -42 -38; 88 94 -30 -26; 70 80 -34 -26; 98 108 -44 -38];   % cycles 8+ (design speed above ~105 found nothing compliant in cycles 5, 7)
w = W(1 + mod(cyc - 8, size(W,1)), :);   if nargin > 3 && ~isempty(wopt), w = wopt; end            % explicit window [w1 w2 du1 du2]   if cyc < 2, w = [65 140 -45 -8]; end
lo = [-3 -3 -1 -9 -1.7 w(3) w(1) 0];   hi = [2 2 3 -1 1.7 w(4) w(2) 1500];
B = load(f).A;   B = B([B.viol] == 0);   [~,o] = sort([B.score]);   B = B(o(1:min(12,end)));
X = reshape([B.x],8,[])';   X(:,7) = w(1) + (w(2) - w(1))*rand(size(X,1),1);   X(:,6) = w(3) + (w(4) - w(3))*rand(size(X,1),1);
Xc = repmat(X, 3, 1);   Xc(:,5) = Xc(:,5) + 0.15*randn(size(Xc,1),1);
search_prof(Ec, file=f, seedX=Xc, pseeds=10*cyc + (1:3), chunk=cyc, tmax=tmax, step=0.02, frac_random=0.03, lo=lo, hi=hi);
msg = deliver_next(E, win=[w(1) w(2) w(3) w(4)]);
fprintf('cycle %d window w %d-%d du %d..%d | %s\n', cyc, w(1), w(2), w(3), w(4), msg);
end
