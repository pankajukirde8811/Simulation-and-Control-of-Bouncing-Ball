function R = bb_sim_map(ctrl, P, noise_std, h_ref_seq)
%BB_SIM_MAP  Bounce-to-bounce simulation of the controlled bouncing ball.
%   R = bb_sim_map(ctrl, P)                 nominal, constant reference
%   R = bb_sim_map(ctrl, P, noise_std)      with speed measurement noise [m/s]
%   R = bb_sim_map(ctrl, P, noise_std, h_ref_seq)   reference per bounce (1xN)
%   Returns R.h (peak heights), R.u (kicks), R.v (launch speeds),
%   R.w (impact speeds), R.dhat (model-error estimate), R.h_ref.
%
%   Plant per impact k:  v(k) = e_true*w(k) + u(k),  w(k+1) = v(k)

if nargin < 3 || isempty(noise_std), noise_std = 0; end
N = P.N;
if nargin < 4 || isempty(h_ref_seq), h_ref_seq = P.h_ref*ones(1,N); end
v_ref_seq = sqrt(2*P.g*h_ref_seq);
uses_est  = any(strcmp(ctrl, {'smc_bl','mpc'}));

w = sqrt(2*P.g*P.h0);          % first impact speed (drop from h0)
dhat = 0;
R.h = zeros(1,N); R.u = zeros(1,N); R.v = zeros(1,N);
R.w = zeros(1,N); R.dhat = zeros(1,N); R.h_ref = h_ref_seq;

for k = 1:N
    idx   = min(k:k+9, N);
    vprev = v_ref_seq(idx);                % reference preview for MPC
    wm    = w + noise_std*randn;           % measured impact speed
    [u, vpred] = bb_controller(ctrl, wm, dhat, P, vprev);
    v  = max(0, P.e_true*w + u);           % real ball (cannot go below ground)
    vm = v + noise_std*randn;              % measured launch speed
    if uses_est
        dhat = dhat + P.L_est*(vm - vpred); % learn the model error
    end
    R.w(k) = w; R.u(k) = u; R.v(k) = v; R.h(k) = v^2/(2*P.g); R.dhat(k) = dhat;
    w = v;                                 % next impact speed
end
end
