%% bb_map_uncontrolled.m - bounce-to-bounce model without control
% Project EC.1 - Simulation and Control of Bouncing Ball
% Step 3: Discrete bounce-to-bounce (Poincare) map of the bouncing ball.
%   v(k+1) = e * v(k)        launch speed after the next bounce
%   h(k)   = v(k)^2 / (2g)   peak height of bounce k
% This is the model used later for deadbeat, sliding mode and MPC control.
clear; clc; close all;

g  = 9.81;      % gravity [m/s^2]
e  = 0.8;       % coefficient of restitution
h0 = 25;        % start height [m]  (same as the Simulink model)
N  = 10;        % number of bounces

v = zeros(1, N);            % launch speed after each bounce [m/s]
v(1) = e * sqrt(2*g*h0);    % first bounce: impact speed from h0, times e

for k = 1:N-1
    v(k+1) = e * v(k);      % impact rule: each bounce keeps factor e of the speed
end

h = v.^2 / (2*g);           % peak height of each bounce

% Show the result
disp(table((1:N)', v', h', 'VariableNames', {'Bounce','v_mps','h_m'}))
f = figure('Color','w');
try, theme(f, 'light'); end %#ok<TRYNC>
stem(1:N, h, 'filled', 'LineWidth', 1.5); grid on;
xlabel('Bounce k'); ylabel('Peak height h_k [m]');
title(sprintf('Bounce-to-bounce map without control (e = %.1f)', e));

% Save the plot
plotDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results', 'plots');
exportgraphics(f, fullfile(plotDir, 'uncontrolled_map.png'), ...
               'BackgroundColor', 'white', 'Resolution', 200);
