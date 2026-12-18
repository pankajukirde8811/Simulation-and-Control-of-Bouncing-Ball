function f = bb_new_fig(name, pos)
%BB_NEW_FIG  New figure with white background (light theme) for the report.
if nargin < 2, pos = [100 100 900 650]; end
f = figure('Name', name, 'Color', 'w', 'Position', pos);
try, theme(f, 'light'); catch, end
end
