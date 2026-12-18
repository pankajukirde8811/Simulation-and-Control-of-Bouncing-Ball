function f = bb_plot_cases(Rs, names, ttl, fname, P)
%BB_PLOT_CASES  Plot peak heights and kicks of several bounce-map results.
%   Rs: cell array of results from bb_sim_map, names: legend entries.
N = numel(Rs{1}.h);
f = bb_new_fig(ttl);
subplot(2,1,1); hold on;
for i = 1:numel(Rs)
    plot(1:N, Rs{i}.h, '-o', 'LineWidth', 1.4, 'MarkerSize', 4);
end
stairs(1:N, Rs{1}.h_ref, 'k--', 'LineWidth', 1.2);
grid on; box on; ylabel('Peak height h_k [m]'); title(ttl);
legend([names(:)', {'target'}], 'Location', 'best');
subplot(2,1,2); hold on;
for i = 1:numel(Rs)
    stairs(1:N, Rs{i}.u, 'LineWidth', 1.4);
end
if isfinite(P.u_max)
    plot([1 N], [P.u_max P.u_max], 'k:', [1 N], -[P.u_max P.u_max], 'k:', 'LineWidth', 1);
end
grid on; box on; xlabel('Bounce k'); ylabel('Kick u_k [m/s]');
title('Control input (velocity kick at impact)');
if ~isempty(fname), bb_save_fig(f, fname); end
end
