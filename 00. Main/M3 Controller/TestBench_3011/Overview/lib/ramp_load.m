function Q = ramp_load(P)
% Turns rectangular load pulses (columns of P, 1 ms) into the shape measured on the bench (mean of studentId_0003 events):
% on: ramp to full in about 0.35 s, 14 % overshoot at 0.4 s, settled at 1 s. off: linear to zero in 0.15 s.
tn = [0 .05 .10 .15 .20 .25 .30 .35 .40 .45 .50 1.0];
vn = [0 .12 .20 .35 .51 .68 .87 1.03 1.14 1.14 1.10 1.0];
Q = P;  N = size(P,1);
for c = 1:size(P,2)
    on  = find(diff([0; P(:,c)]) > 0);  off = find(diff([0; P(:,c)]) < 0);
    for i = on'
        e = off(find(off > i, 1));  if isempty(e), e = N+1; end
        k = (i:e-1)';  L = P(i,c);
        Q(k,c) = L*interp1(tn, vn, min((k-i)*1e-3, 1.0));
        if e <= N
            last = Q(e-1,c);  m = (e:min(e+149,N))';
            Q(m,c) = last*(1 - (m-e+1)/150);
        end
    end
end
end
