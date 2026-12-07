%% plot_table_1206.m  -  table of the 10 controllers in Controllers_1206 with a footnote on the two crossover columns (wc and wc freq_analysis)
% Reads only overview_1206.csv (no simulation). Writes figures/00_table.png.

here = fileparts(mfilename('fullpath'));
out  = fullfile(here, '..', 'controllers', 'Controllers_1206');   fig = fullfile(out, 'figures');
if ~isfolder(fig), mkdir(fig); end
OV = readtable(fullfile(out, 'overview_1206.csv'), 'TextType', 'string');
n  = height(OV);

cols = {'Controller','du_nom\n[°CA]','w_nom\n[rad/s]','K_I','J\nmodel','J\ntrack','J\nthrottle','mu','wc design pt\n[rad/s]', ...
        'wc worst case\nteam tool [rad/s]','th\n[rad/s]','ig\n[rad/s]','obs.\nratio','min w\n[rad/s]','stalls +2 rev\n(of 5)'};
xw = [0.08 0.07 0.07 0.04 0.05 0.05 0.06 0.04 0.10 0.13 0.06 0.06 0.06 0.07 0.10];  xw = xw/sum(xw)*0.96;
x0 = 0.02 + [0 cumsum(xw(1:end-1))];

f = figure('Color','w','Position',[40 40 1500 620]);  ax = axes(f, 'Position',[0 0 1 1]);
axis(ax, 'off');  xlim(ax, [0 1]);  ylim(ax, [0 1]);  hold(ax, 'on');
y0 = 0.76;  dy = 0.062;
text(ax, 0.02, 0.975, 'Controllers of 06.12.2026 (William/Controllers\_1206), calibrated model, design point 94 rad/s', ...
     'FontWeight','bold', 'FontSize',12);
for j = 1:numel(cols), text(ax, x0(j), y0+0.07, sprintf(cols{j}), 'FontWeight','bold', 'FontSize',9, 'Interpreter','none', 'VerticalAlignment','bottom'); end
for i = 1:n
    if mod(i,2) == 0, rectangle(ax, 'Position',[0.015 y0-(i-1)*dy-0.03 0.97 dy], 'FaceColor',[0.95 0.95 0.95], 'EdgeColor','none'); end
    v = {char(extractBefore(OV.file(i), "_")), sprintf('%.0f', OV.du_nom(i)), sprintf('%.0f', OV.w_design(i)), sprintf('%.0f', OV.K1(i)), ...
         sprintf('%.0f', OV.J(i)), sprintf('%.0f', OV.J_track(i)), sprintf('%.0f', OV.J_act(i)), sprintf('%.2f', OV.mu(i)), ...
         sprintf('%.1f', OV.wc(i)), sprintf('%.1f', OV.wc_freq_analysis(i)), sprintf('%.1f', OV.th(i)), sprintf('%.0f', OV.ig(i)), ...
         sprintf('%.1f', OV.obs_ratio(i)), sprintf('%.0f', OV.w_min(i)), sprintf('%d of 5', OV.stalls_nrev2_of5(i))};
    for j = 1:numel(v), text(ax, x0(j), y0-(i-1)*dy, v{j}, 'FontSize',10, 'Interpreter','none'); end
end

exportgraphics(f, fullfile(fig, '00_table.png'), 'Resolution', 150);
fprintf('saved %s\n', fullfile(fig, '00_table.png'));
