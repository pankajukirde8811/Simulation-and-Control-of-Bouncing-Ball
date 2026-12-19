%% bb_deadbeat.m - Deadbeat control of the bouncing ball (bounce-to-bounce)
% Project EC.1 - Simulation and Control of Bouncing Ball
% Step 4: Discrete deadbeat controller on the bounce-to-bounce map.
%
% Model (one step = one impact):
%   v(k) = e_true * w(k) + u(k)    launch speed after impact k
%   w(k+1) = v(k)                  next impact speed = launch speed (no drag)
%   h(k) = v(k)^2 / (2g)           peak height after impact k
% u(k) = velocity "kick" added at impact k (control input, + up / - brake)
%
% Deadbeat law (closed-loop pole at 0 -> error zero after ONE bounce):
%   u(k) = v_ref - e_model * w(k),   v_ref = sqrt(2 g h_ref)
clear; clc; close all;

%% Parameters
g     = 9.81;               % gravity [m/s^2]
h0    = 25;                 % start height [m] (same as Simulink model)
N     = 12;                 % number of bounces
h_ref = 10;                 % target peak height [m]
v_ref = sqrt(2*g*h_ref);    % target launch speed [m/s]
e_model = 0.8;              % e used by the controller

% Test cases: {name, true e, kick limit |u|max [m/s]}
cases = { 'Ideal (e known, no limit)',        0.8, inf;
          'Limited kick (|u| <= 3 m/s)',      0.8, 3;
          'Wrong model (true e = 0.7)',       0.7, inf };

plotDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results', 'plots');
H = zeros(size(cases,1), N);
U = zeros(size(cases,1), N);

%% Simulation of each case
for c = 1:size(cases,1)
    e_true = cases{c,2};
    u_max  = cases{c,3};
    w = sqrt(2*g*h0);                 % first impact speed (falling from h0)
    for k = 1:N
        u = v_ref - e_model * w;      % deadbeat law
        u = max(-u_max, min(u_max, u)); % actuator limit (saturation)
        v = e_true * w + u;           % impact with kick
        H(c,k) = v^2 / (2*g);         % resulting peak height
        U(c,k) = u;
        w = v;                        % next impact speed
    end
end

%% Results table (first 6 bounces)
fprintf('Target height h_ref = %.1f m\n\n', h_ref);
for c = 1:size(cases,1)
    fprintf('%-32s  h = %s m\n', cases{c,1}, sprintf('%6.2f', H(c,1:6)));
end
fprintf('\nWrong model: final height %.2f m, theory h_ref/1.1^2 = %.2f m\n', ...
        H(3,end), h_ref/1.1^2);

%% Plots
f = figure('Color','w', 'Position', [100 100 800 600]);
try, theme(f, 'light'); end %#ok<TRYNC>
subplot(2,1,1); hold on;
for c = 1:size(cases,1)
    plot(1:N, H(c,:), '-o', 'LineWidth', 1.5);
end
yline(h_ref, 'k--', 'h_{ref}', 'LineWidth', 1.2);
grid on; ylabel('Peak height h_k [m]');
title('Deadbeat control of the bouncing ball');
legend([cases(:,1); {'target'}], 'Location', 'northeast');

subplot(2,1,2); hold on;
for c = 1:size(cases,1)
    stairs(1:N, U(c,:), 'LineWidth', 1.5);
end
grid on; xlabel('Bounce k'); ylabel('Kick u_k [m/s]');
title('Control input (velocity kick at impact)');

exportgraphics(f, fullfile(plotDir, 'deadbeat_cases.png'), ...
               'BackgroundColor', 'white', 'Resolution', 200);
