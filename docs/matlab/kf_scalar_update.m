function [x, P, used] = kf_scalar_update(x, P, i, y, var, gate_min, p)
%KF_SCALAR_UPDATE One measurement of state i (kalman.c scalar_update).
%   y    innovation, already formed against the estimate at the
%        measurement's epoch (see history_at)
%   var  measurement variance
% Refused when y^2 > gate_sigma^2 * S and |y| > gate_min (S = P(i,i) + var).
% The correction is applied to the current posterior.
S = P(i, i) + var;
used = false;
if ~(S > 0) || ~(var > 0), return; end
if y^2 > p.gate_sigma^2 * S && y^2 > gate_min^2, return; end
k = P(:, i) / S;
x = x + k * y;
P = P - k * P(i, :);
used = true;
end
