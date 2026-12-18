function S = bb_sim_hybrid(ctrl, P, Tend, dt)
%BB_SIM_HYBRID  Exact event-driven simulation of the controlled bouncing ball
%   in continuous time (flight = exact parabola, controller at each impact).
%   S = bb_sim_hybrid(ctrl, P, Tend, dt)
%   Returns S.t, S.h, S.v (time signals), S.t_imp, S.u (impact times, kicks).
%   This is the "MATLAB code" version of the Simulink model.

if nargin < 3 || isempty(Tend), Tend = 30; end
if nargin < 4 || isempty(dt),   dt = 0.005;  end
g = P.g;
t = 0; h = P.h0; v = 0; dhat = 0;
uses_est = any(strcmp(ctrl, {'smc_bl','mpc'}));
T = []; H = []; V = []; S.t_imp = []; S.u = []; S.w = [];

while t < Tend
    tf = (v + sqrt(v^2 + 2*g*h))/g;            % time until next impact
    tt = (0:dt:tf)';
    if tt(end) < tf, tt = [tt; tf]; end
    T = [T; t + tt]; H = [H; h + v*tt - g/2*tt.^2]; V = [V; v - g*tt]; %#ok<AGROW>
    t = t + tf;
    w = sqrt(v^2 + 2*g*h);                     % impact speed
    [u, vpred] = bb_controller(ctrl, w, dhat, P);
    vplus = max(0, P.e_true*w + u);
    if uses_est, dhat = dhat + P.L_est*(vplus - vpred); end
    S.t_imp(end+1) = t; S.u(end+1) = u; S.w(end+1) = w;
    if vplus < 1e-3                            % ball at rest (Zeno limit)
        tr = (t:0.05:Tend)';
        T = [T; tr]; H = [H; zeros(size(tr))]; V = [V; zeros(size(tr))]; %#ok<AGROW>
        break
    end
    h = 0; v = vplus;
end
keep = T <= Tend;
S.t = T(keep); S.h = max(0, H(keep)); S.v = V(keep);
end
