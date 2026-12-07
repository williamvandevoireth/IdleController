%% compare_model_engine_0712.m  -  controllers A-E: real engine vs our ParID model vs calibrated model
% Same reference, load and ambient values as in each run. Three windows with identical axes + a table (also saved as CSV).
% "ParID model" = parameters of LinModels_bench.mat (incl. bench speed sensor). "Calibrated" = data/calibration.mat,
% with per-revolution noise (tools/noisegen.m), both fitted on runs 0070, 0072, 0074 (only 0071 and 0073 are an unseen test for it).
here = fileparts(mfilename('fullpath'));   m3 = fullfile(here, '..', '..', 'M3 Controller');
addpath(fullfile(here, 'tools'));
bd = fullfile(m3, 'Testbench_0712');   out = fullfile(here, 'figures', 'bench_0712');   if ~isfolder(out), mkdir(out); end
F = load(fullfile(here, 'data', 'calibration.mat'));
id = load(fullfile(m3, 'LinModels_bench.mat')).ident;
parID = [id.beta0 1 1 1 id.Theta_e id.Vm 0 0];
src = {'Real engine', 'ParID model', 'Calibrated + noise'};
f = dir(fullfile(bd, '*_c*.mat'));   [~,o] = sort({f.name});   f = f(o);
R = cell(5,3);   rows = {};   names = strings(1,5);
for i = 1:5
    m = load(fullfile(bd, sprintf('ctrltest_%04d.mat', 69+i))).meas;
    g = @(s) double(m.(s).signals.values(:));
    c = load(fullfile(bd, f(i).name));   names(i) = extractBefore(f(i).name, '_du');
    n = numel(m.time);   t = m.omega_e.time(:);
    pr = struct('ref', g('omega_e_desired'), 'Pl', g('u_l').*g('P_l'), 'amb', [mean(g('T_a')) mean(g('p_a')) mean(g('T_m')) mean(g('p_e'))]);
    cmd = g('cont_out');   cmd(end+1:n) = cmd(end);
    sig = {g('omega_e'), cmd, g('du_ign')};
    p = {parID, F.par};
    for s = 2:3
        me = zeros(n,1);  ig = me;  tq = me;
        if s == 3, [me, ig, tq] = noisegen(pr.ref, F.nzp, 41+i); end    % per-revolution torque and ignition noise
        [~, w, u, du] = runsim(c, p{s-1}, F.G, pr, me, ig, tq);
        sig(s,:) = {w, u, du};
    end
    km = (1/(1 - F.G.kv(10)*c.ISCS_Tu(2,2)^2))^2.5;
    for s = 1:3
        [w, u, du] = sig{s,:};
        Jt = cumsum(0.2*km*abs(w - pr.ref))*1e-3;   Ja = [0; cumsum(abs(diff(u)))];
        hp = w - movmean(w, 1000);
        R{i,s} = struct('t', t, 'ref', pr.ref, 'w', w, 'u', u, 'du', du, 'J', Jt + Ja, 'load', pr.Pl > 0);
        rows(end+1,:) = {sprintf('%04d %s', 69+i, names(i)), src{s}, Jt(end) + Ja(end), Jt(end), Ja(end), min(w), max(w), ...
                         rms(w - pr.ref), rms(hp), mean(u), mean(du), rms(w - sig{1,1})}; %#ok<SAGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'run','source','J','J_track','J_throttle','w_min','w_max','RMSE_ref','osc_rms','u_mean','du_mean','w_diff_engine'});
for v = 3:width(T), T.(v) = round(T.(v), 1 + (v >= 10 && v <= 11)); end
disp(T);   writetable(T, fullfile(out, 'model_vs_engine.csv'));
fprintf('J side by side:\n');
disp(array2table(reshape(T.J, 3, 5).', 'VariableNames', {'Engine','ParID_model','Calibrated_noise'}, 'RowNames', cellstr(names)));

yl = {'\omega_e [rad/s]', 'u_\alpha command [%]', '\Deltau_{ign} [degCA]', 'cost J'};
lim = [50 200; 0 8; -52 2; 0 1.05*max(cellfun(@(r) r.J(end), R(:)))];
col = lines(5);
for s = 1:3
    fig = figure('Name', src{s}, 'Position', [20+420*(s-1) 60 900 900]);
    tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');   title(tl, [src{s} ': controllers A-E']);
    for k = 1:4
        ax = nexttile; hold(ax, 'on'); grid(ax, 'on'); ylabel(ax, yl{k}); ylim(ax, lim(k,:));
        t = R{1,s}.t;   on = R{1,s}.load.';   a = t(diff([false on]) == 1);   b = t(diff([on false]) == -1);
        for j = 1:numel(a)
            patch(ax, [a(j) b(j) b(j) a(j)], lim(k,[1 1 2 2]), [0.5 0.5 0.5], 'FaceAlpha', 0.15, 'EdgeColor', 'none', 'HandleVisibility', 'off');
        end
        if k == 1, plot(ax, t, R{1,s}.ref, 'k', 'DisplayName', 'reference'); end
        for i = 1:5
            y = {R{i,s}.w, R{i,s}.u, R{i,s}.du, R{i,s}.J};
            plot(ax, R{i,s}.t, y{k}, 'Color', col(i,:), 'DisplayName', names(i));
        end
        if k == 1 || k == 4, legend(ax, 'Interpreter', 'none', 'Location', 'eastoutside'); end
    end
    xlabel('t [s]');
    exportgraphics(fig, fullfile(out, sprintf('all_five_%s.png', strrep(lower(src{s}), ' ', '_'))), 'Resolution', 130);
end
fprintf('Figures and model_vs_engine.csv saved in %s\n', out);
