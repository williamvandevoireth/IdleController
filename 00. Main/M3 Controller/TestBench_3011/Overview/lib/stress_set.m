function [S, names, grp] = stress_set(E, mk, wlow)
if nargin < 3, wlow = 90; end
% 11 robust_test cases (3 profiles each) plus extras. du_min -30 as in test_controller / robust_test.
id0 = E.ident;  N = numel(mk.t);  sh = @(s) mod(s*7919*13, N);
P = {'Theta_e',0.85,'Theta-15%'; 'Theta_e',1.25,'Theta+25%'; 'alpha1',1.2,'a1+20%'; 'alpha1',0.8,'a1-20%'; ...
     'Vm',0.6,'Vm x0.6'; 'Vm',1.5,'Vm x1.5'; 'eta0',0.9,'eta0-10%'; 'beta0',1.3,'beta0+30%'; 'gamma0',0.9,'gamma0-10%'};
S = [];  names = {};  grp = [];  g = 0;
    function add(name, ns, id, d, tau, kzf)
        g = g+1;  names{g} = name;
        for s = 1:3
            x = comp_scen(E, mk, s, ns, sh(s), -30, id, d, tau, wlow, 1200);  x.kz = x.kz*kzf;
            S = [S, x];  grp(end+1) = g; %#ok<AGROW>
        end
    end
add('lag',1.5,id0,20,0.05,1);  add('noise x2',2,id0,0,0,1);
for i = 1:size(P,1), id = id0;  id.(P{i,1}) = id.(P{i,1})*P{i,2};  add(P{i,3},1.5,id,0,0,1); end
add('dead ignition',1.5,id0,0,0,0);
id = id0;  id.Vm = 1.5*id.Vm;  add('lag+Vm',1.5,id,20,0.05,1);
% fixed profiles: sudden down-steps without load, and 190->90 with load 1 s later
t = mk.t;
for from = [130 170 200]
    x = comp_scen(E, mk, 1, 1.5, 0, -30, id0, 0, 0, 90, 1200);
    x.wref(:) = nan;  x.wref(t>=5) = from;  x.wref(t>=30) = 70;  x.wref(t>=55) = from;  x.wref(t>=80) = 70;  x.load(:) = 0;
    g = g+1;  names{g} = sprintf('down %d->70',from);  S = [S x];  grp(end+1) = g;
end
x = comp_scen(E, mk, 1, 1.5, 0, -30, id0, 0, 0, 90, 1200);
x.wref(:) = nan;  x.wref(t>=5) = 190;  x.wref(t>=30) = 90;  x.wref(t>=55) = 190;  x.wref(t>=80) = 90;
x.load(:) = 0;  x.load(t>=31 & t<45) = 1200;  x.load(t>=81 & t<95) = 1200;
g = g+1;  names{g} = 'down+load';  S = [S x];  grp(end+1) = g;
end
