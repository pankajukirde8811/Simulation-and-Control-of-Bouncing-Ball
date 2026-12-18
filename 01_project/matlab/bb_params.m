function P = bb_params()
%BB_PARAMS  Common parameters of the bouncing ball project (EC.1).
%   P = bb_params() returns a struct used by all simulations and controllers.
%   Change values here once instead of in every script.

% Physics
P.g       = 9.81;              % gravity [m/s^2]
P.h0      = 25;                % drop height at t = 0 [m] (same as Simulink model)
P.e_model = 0.8;               % coefficient of restitution assumed by the controller
P.e_true  = 0.8;               % real coefficient of restitution of the ball (plant)

% Control task
P.h_ref   = 10;                % target peak height [m]
P.v_ref   = sqrt(2*P.g*P.h_ref); % target launch speed after impact [m/s]
P.N       = 20;                % number of simulated bounces
P.u_max   = Inf;               % actuator limit |u| <= u_max [m/s] (Inf = no limit)

% Sliding mode control (Gao reaching law)
P.q       = 0.5;               % convergence rate (error factor 1-q per bounce)
P.eps_sign = 1.5;              % switching gain for sign() version [m/s]
P.eps_bl  = 1.0;               % switching gain for boundary-layer version [m/s]
P.phi     = 1.0;               % boundary layer width [m/s]

% Disturbance (model error) estimator, used by 'smc_bl' and 'mpc'
P.L_est   = 1.0;               % estimator gain (1 = full correction each bounce)

% Model predictive control
P.mpc_Np   = 5;                % prediction horizon [bounces] (max 10)
P.mpc_Q    = 1.0;              % weight on speed error (v - v_ref)^2
P.mpc_R    = 0.1;              % weight on kick deviation (u - u_ss)^2
P.mpc_iter = 200;              % projected-gradient iterations of the QP solver
end
