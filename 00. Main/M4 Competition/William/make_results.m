%% make_results.m  -  reproduces the 07.12 analysis and the check of the two submission controllers
% Run from anywhere (paths are relative to this file). Needs Control System Toolbox. About 1 min.
here = fileparts(mfilename('fullpath'));  main_ = fileparts(fileparts(here));  m3 = fullfile(main_,'M3 Controller');
addpath(fullfile(here,'tools'), fullfile(m3,'_Testing'));
F = load(fullfile(here,'data','calibration.mat'));      % par, G, variants (see README)
bd = fullfile(m3,'Testbench_0712');  f = dir(fullfile(bd,'*_c*.mat'));  [~,o] = sort({f.name});  f = f(o);
D = struct();
fprintf('\nBENCH 07.12 (J as manual p.39, throttle = cont_out)\n run  ctrl      J    track  thr   minw  RMSE | calibrated sim: J   speed RMS\n');
for i = 1:5
  m = load(fullfile(bd, sprintf('ctrltest_%04d.mat',69+i))).meas;  g = @(s) double(m.(s).signals.values(:));
  c = load(fullfile(bd,f(i).name));  n = numel(m.time);  co = g('cont_out');  co(end+1:n) = co(end);
  d = struct('c',c, 'w',g('omega_e'), 'u',co, 'du',g('du_ign'), 'ref',g('omega_e_desired'), 'Pl',g('u_l').*g('P_l'), ...
             'amb',[mean(g('T_a')) mean(g('p_a')) mean(g('T_m')) mean(g('p_e'))]);
  km = (1/(1-F.G.kv(10)*c.ISCS_Tu(2,2)^2))^2.5;
  Jt = sum(0.2*km*abs(d.w-d.ref))*1e-3;  Ja = sum(abs(diff(co)));  d.J = Jt+Ja;
  [S,ws,us,ds] = runsim(c,F.par,F.G,d,zeros(n,1),zeros(n,1));
  fprintf('%4d  %-6s %5.0f  %5.0f %4.0f  %5.1f  %4.1f |  %5.0f   %4.1f\n', 69+i, extractBefore(f(i).name,'_du'), d.J, Jt, Ja, min(d.w), rms(d.w-d.ref), S.J, rms(ws-d.w));
  d.ws = ws;  d.us = us;  d.ds = ds;  d.t = (0:n-1)'*1e-3;  if i == 1, D = d; else, D(i) = d; end
end
fig = figure('Visible','off','Position',[0 0 1300 1100]);  tiledlayout(5,3,'TileSpacing','compact');
for i = 1:5
  nexttile; plot(D(i).t,D(i).ref,'k',D(i).t,D(i).w,D(i).t,D(i).ws); ylabel(sprintf('%d  \\omega [rad/s]',69+i)); if i==1, title('speed (ref, bench, sim)'); end
  nexttile; plot(D(i).t,D(i).u,D(i).t,D(i).us); ylabel('u_\alpha [%]'); if i==1, title('throttle'); end
  nexttile; plot(D(i).t,D(i).du,D(i).t,D(i).ds); ylabel('\Deltau [degCA]'); if i==1, title('ignition'); end
end
exportgraphics(fig, fullfile(here,'figures','bench_vs_calibrated_sim.png'),'Resolution',110);  close(fig);

%% submission files: format and behaviour on the 07.12 profile
files = {fullfile(here,'submit','controller1.mat'), fullfile(here,'submit','controller2.mat'), ...
         fullfile(here,'alternatives','R1_robust_ignition.mat'), fullfile(here,'alternatives','R2_robust_ignition.mat')};
fprintf('\nSUBMISSION CHECK\n');
fig = figure('Visible','off','Position',[0 0 1300 800]);  tiledlayout(3,1);  ax = [nexttile nexttile nexttile];  hold(ax,'on');
plot(ax(1),D(3).t,D(3).ref,'k');
for i = 1:numel(files)
  c = load(files{i});
  ok = isequal(size(c.ISCS_Ad),[12 12]) && isequal(size(c.ISCS_Bd),[12 1]) && isequal(size(c.ISCS_Cd),[2 12]) && isequal(size(c.ISCS_Dd),[2 1]) ...
       && isequal(size(c.ISCS_Tu),[2 2]) && isscalar(c.ISCS_Ty) && numel(fieldnames(c)) == 6;
  [S,w,u,du] = runsim(c,F.par,F.G,D(3),zeros(numel(D(3).ref),1),zeros(numel(D(3).ref),1));
  [~,nm] = fileparts(files{i});
  fprintf('%-20s format ok %d | du_nom %.1f w_nom %.0f | sim J %.0f minw %.1f | max|eig(Ad)| %.6f\n', nm, ok, c.ISCS_Tu(2,2), c.ISCS_Ty, S.J, S.wmin, max(abs(eig(c.ISCS_Ad))));
  if i <= 2, col = [0 0.45 0.74; 0.85 0.33 0.1]; plot(ax(1),D(3).t,w,'Color',col(i,:)); plot(ax(2),D(3).t,u,'Color',col(i,:)); plot(ax(3),D(3).t,du,'Color',col(i,:)); end
end
legend(ax(1),{'ref','controller1','controller2'});  ylabel(ax(1),'\omega [rad/s]');  ylabel(ax(2),'u_\alpha [%]');  ylabel(ax(3),'\Deltau [degCA]');
exportgraphics(fig, fullfile(here,'figures','submission_on_0712_profile.png'),'Resolution',120);  close(fig);
