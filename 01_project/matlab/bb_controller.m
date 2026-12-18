function [u, v_pred] = bb_controller(ctrl, w, dhat, P, vref_prev)
%BB_CONTROLLER  Velocity kick u applied at one impact of the bouncing ball.
%   [u, v_pred] = bb_controller(ctrl, w, dhat, P, vref_prev)
%   ctrl      : 'none' | 'deadbeat' | 'smc_sign' | 'smc_bl' | 'mpc'
%   w         : measured impact speed (magnitude) [m/s]
%   dhat      : current estimate of the model error (disturbance) [m/s]
%   P         : parameter struct from bb_params()
%   vref_prev : (optional) reference launch speeds for this and the next
%               bounces (preview, used by MPC). Default: P.v_ref
%   u         : velocity kick [m/s] (+ = push up, - = brake), saturated
%   v_pred    : launch speed predicted by the controller model,
%               v_pred = e_model*w + u + dhat (used by the estimator)
%
%   Model per impact:  v = e*w + u   (v = launch speed after the impact)

if nargin < 5 || isempty(vref_prev)
    vref_prev = P.v_ref;
end
vr     = vref_prev(1);
s_prev = w - vr;              % sliding variable of the previous bounce (w = last v)

switch ctrl
    case 'none'
        u = 0;
    case 'deadbeat'           % error zero after one bounce (pole at 0)
        u = vr - P.e_model*w;
    case 'smc_sign'           % discrete SMC, Gao reaching law with sign()
        s_des = (1 - P.q)*s_prev - P.eps_sign*sign(s_prev);
        u = vr + s_des - P.e_model*w;
    case 'smc_bl'             % SMC with boundary layer + disturbance estimate
        s_des = (1 - P.q)*s_prev - P.eps_bl*min(1, max(-1, s_prev/P.phi));
        u = vr + s_des - P.e_model*w - dhat;
    case 'mpc'                % MPC with preview and constraints
        vpad = zeros(10,1);
        n = min(10, numel(vref_prev));
        vpad(1:n) = vref_prev(1:n);
        vpad(n+1:end) = vref_prev(n);
        u = bb_mpc_core(w, dhat, P.e_model, vpad, P.mpc_Np, P.mpc_Q, ...
                        P.mpc_R, P.u_max, P.mpc_iter);
    otherwise
        error('bb_controller: unknown controller "%s"', ctrl);
end

u = min(P.u_max, max(-P.u_max, u));     % actuator limit
v_pred = P.e_model*w + u + dhat;
end
