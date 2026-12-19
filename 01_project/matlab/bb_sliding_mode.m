%% bb_sliding_mode.m - Discrete sliding mode control of the bouncing ball
% Project EC.1 - Simulation and Control of Bouncing Ball
% Step 5: Discrete-time sliding mode control (SMC) on the bounce-to-bounce map,
% tested with a WRONG MODEL (controller assumes e = 0.8, real ball has e = 0.7).
%
% Model (one step = one impact):
%   v(k) = e_true * w(k) + u(k)     launch speed after impact k
%   w(k+1) = v(k)                   next impact speed
%   h(k) = v(k)^2 / (2g)            peak height
%
% Sliding variable (error in launch speed):  s(k) = v(k) - v_ref
% Gao reaching law (discrete):  s(k) = (1-q)*s(k-1) - eps*sgn(s(k-1))
%   q   : how fast the error shrinks (0 < q < 1)
%   eps : switching gain, pushes s towards 0 against disturbances
% Model error acts as a disturbance d(k) = (e_true - e_model)*w(k).
%
% Three controllers are compared:
%   1) Deadbeat (Step 4)                 -> steady error (8.26 m instead of 10 m)
%   2) SMC with sign()                   -> robust but CHATTERING
%   3) SMC with boundary layer sat(s/phi)
%      + disturbance estimation          -> smooth and reaches 10 m
clear; clc; close all;

%% Parameters
g       = 9.81;             % gravity [m/s^2]
h0      = 25;               % start height [m]
N       = 20;               % number of bounces
h_ref   = 10;               % target peak height [m]
v_ref   = sqrt(2*g*h_ref);  % target launch speed [m/s]
e_model = 0.8;              % e assumed by the controller
e_true  = 0.7;              % real e of the ball (model error!)

q   = 0.5;                  % reaching law: error halves every bounce
eps = 1.5;                  % switching gain (sign version) [m/s]
eps_bl = 1.0;               % switching gain (boundary-layer version) [m/s]
phi = 1.0;                  % boundary layer width [m/s]

names = {'Deadbeat (Step 4)', ...
         'SMC with sign() - chattering', ...
         'SMC boundary layer + disturbance estimate'};
H = zeros(3, N);  U = zeros(3, N);

%% Simulation
for c = 1:3
    w      = sqrt(2*g*h0);       % first impact speed
    s_prev = w - v_ref;          % initial error
    d_hat  = 0;                  % disturbance estimate
    for k = 1:N
        switch c
            case 1   % deadbeat
                s_des = 0;
                u = v_ref - e_model*w;
            case 2   % SMC, sign function
                s_des = (1-q)*s_prev - eps*sign(s_prev);
                u = v_ref + s_des - e_model*w;
            case 3   % SMC, boundary layer + disturbance estimation
                s_des = (1-q)*s_prev - eps_bl*max(-1, min(1, s_prev/phi));
                u = v_ref + s_des - e_model*w - d_hat;
        end
        v = e_true*w + u;        % real ball (e_true, not e_model)
        s = v - v_ref;
        if c == 3
            d_hat = d_hat + (s - s_des);   % learn the model error
        end
        H(c,k) = v^2/(2*g);  U(c,k) = u;
        s_prev = s;  w = v;
    end
end

%% Results
fprintf('Target h_ref = %.1f m, controller e = %.1f, real e = %.1f\n\n', ...
        h_ref, e_model, e_true);
for c = 1:3
    fprintf('%-42s last 4 peaks: %s m\n', names{c}, sprintf('%6.2f', H(c,end-3:end)));
end

%% Plots
plotDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results', 'plots');
f = figure('Color','w', 'Position', [100 100 850 620]);
try, theme(f, 'light'); end %#ok<TRYNC>
subplot(2,1,1); hold on;
for c = 1:3, plot(1:N, H(c,:), '-o', 'LineWidth', 1.5); end
yline(h_ref, 'k--', 'LineWidth', 1.2);
grid on; ylabel('Peak height h_k [m]');
title(sprintf('Sliding mode vs deadbeat with model error (e_{real} = %.1f, e_{model} = %.1f)', ...
      e_true, e_model));
legend([names, {'target'}], 'Location', 'southeast');
subplot(2,1,2); hold on;
for c = 1:3, stairs(1:N, U(c,:), 'LineWidth', 1.5); end
grid on; xlabel('Bounce k'); ylabel('Kick u_k [m/s]');
title('Control input (velocity kick at impact)');
exportgraphics(f, fullfile(plotDir, 'sliding_mode_vs_deadbeat.png'), ...
               'BackgroundColor', 'white', 'Resolution', 200);
