function fn = save_fig_temp(f, name)
%SAVE_FIG_TEMP  Saves figure f as PNG in ~/Desktop/temp (created if missing), so that all figures of the Jeremie tools
% end up in one place. name: file name without extension (characters that are not letters, digits, - or _ are replaced).
d = fullfile(getenv('HOME'), 'Desktop', 'temp');
if ~isfolder(d), mkdir(d); end
name = regexprep(char(name), '[^\w\-\.]', '_');
fn = fullfile(d, [name '.png']);
exportgraphics(f, fn);
end
