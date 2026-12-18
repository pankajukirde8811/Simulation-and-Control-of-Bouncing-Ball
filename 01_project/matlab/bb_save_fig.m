function bb_save_fig(f, name)
%BB_SAVE_FIG  Save figure f as PNG in 01_project/results/plots (white background).
plotDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results', 'plots');
if ~isfolder(plotDir), mkdir(plotDir); end
file = fullfile(plotDir, [name '.png']);
if exist('exportgraphics', 'file') || exist('exportgraphics', 'builtin')
    exportgraphics(f, file, 'BackgroundColor', 'white', 'Resolution', 200);
else
    print(f, file, '-dpng', '-r150');   % fallback (older MATLAB / Octave)
end
fprintf('  saved plot: %s.png\n', name);
end
