function m = bb_metrics(R, tol)
%BB_METRICS  Performance numbers of one bounce-map result.
%   m.settle : first bounce after which |h - h_ref| < tol for all later bounces
%   m.err    : mean |h - h_ref| over the last 5 bounces [m] (steady-state error)
%   m.umax   : largest |u| [m/s],   m.effort : sum of u^2 [m^2/s^2]
if nargin < 2, tol = 0.2; end
e = abs(R.h - R.h_ref);
N = numel(e);
m.settle = NaN;
for k = 1:N
    if all(e(k:end) < tol), m.settle = k; break; end
end
m.err    = mean(e(end-4:end));
m.umax   = max(abs(R.u));
m.effort = sum(R.u.^2);
end
