%% bb_uncontrolled_sweep.m
% Project EC.1 - Simulation and Control of Bouncing Ball
% Step 2: Simulate the UNCONTROLLED bouncing ball in Simulink for several
% coefficients of restitution e, save the plots, and check the result
% against the theory:  first peak height  h1 = e^2 * h0.
%
% Model: copy of the MathWorks example "sldemo_bounce" (Simulation of a
% Bouncing Ball), saved as 01_project/simulink/bb_uncontrolled.slx

clear; clc; close all;

%% Paths (works from any current folder)
thisDir  = fileparts(mfilename('fullpath'));          % .../01_project/matlab
projRoot = fileparts(fileparts(thisDir));             % .../bouncing-ball
mdlDir   = fullfile(projRoot, '01_project', 'simulink');
plotDir  = fullfile(projRoot, '01_project', 'results', 'plots');
mdl      = 'bb_uncontrolled';

%% 1) Create our copy of the example model (only the first time)
if ~isfile(fullfile(mdlDir, [mdl '.slx']))
    oldDir = pwd;
    openExample('simulink_general/sldemo_bounceExample');   % opens sldemo_bounce
    save_system('sldemo_bounce', fullfile(mdlDir, [mdl '.slx']));
    close_system(mdl);
    cd(oldDir);
end
addpath(mdlDir);
load_system(mdl);

% The only Gain block in the model is the coefficient of restitution (-e)
g   = find_system(mdl, 'BlockType', 'Gain');
blk = g{1};

%% 2) Simulate for different e
evs = [0.5 0.8 0.9];
R   = cell(numel(evs), 3);
fprintf('  e     h0 [m]   first peak sim [m]   theory e^2*h0 [m]\n');
for i = 1:numel(evs)
    ev = evs(i);
    set_param(blk, 'Gain', num2str(-ev));
    out = sim(mdl, 'SaveOutput','on', 'OutputSaveName','yout', ...
                   'SaveFormat','Dataset', 'SaveTime','on');
    t = out.yout{1}.Values.Time;      % time [s]
    P = out.yout{1}.Values.Data;      % position h [m]
    V = out.yout{2}.Values.Data;      % velocity v [m/s]
    R(i,:) = {t, P, V};

    % Check against theory: first local maximum after the first impact
    pk = P(islocalmax(P));
    fprintf('%4.1f   %6.2f   %18.2f   %17.2f\n', ev, P(1), pk(1), ev^2*P(1));

    % Plot position and velocity
    f = figure('Name', sprintf('e = %.1f', ev), 'Color', 'w');
    try, theme(f, 'light'); end %#ok<TRYNC>
    subplot(2,1,1); plot(t, P, 'LineWidth', 1.5); grid on;
    ylabel('Position h [m]');
    title(sprintf('Bouncing ball without control (e = %.1f)', ev));
    subplot(2,1,2); plot(t, V, 'LineWidth', 1.5); grid on;
    ylabel('Velocity v [m/s]'); xlabel('Time [s]');
    exportgraphics(f, fullfile(plotDir, sprintf('uncontrolled_e%02d.png', round(ev*10))), ...
                   'BackgroundColor', 'white', 'Resolution', 200);
end

%% 3) Comparison plot of all e values
f = figure('Name', 'Comparison', 'Color', 'w');
try, theme(f, 'light'); end %#ok<TRYNC>
hold on;
for i = 1:numel(evs)
    plot(R{i,1}, R{i,2}, 'LineWidth', 1.5);
end
grid on; xlabel('Time [s]'); ylabel('Position h [m]');
title('Effect of the coefficient of restitution e');
legend(arrayfun(@(v) sprintf('e = %.1f', v), evs, 'UniformOutput', false));
exportgraphics(f, fullfile(plotDir, 'uncontrolled_compare_e.png'), ...
               'BackgroundColor', 'white', 'Resolution', 200);

%% 4) Restore the nominal value e = 0.8 and save the model
set_param(blk, 'Gain', '-0.8');
save_system(mdl);
fprintf('\nDone. Plots saved in:\n  %s\n', plotDir);
