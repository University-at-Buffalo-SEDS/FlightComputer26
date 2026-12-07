function [x, P] = descent_kf_update(x, P, z, R, p)
%DESCENT_KF_UPDATE The descent position update (kalman.c descent_update_z).
%   z  [lon; lat; h]: GPS offsets from the rail and the altitude (the
%      barometer's, or with the barometer out the GPS altitude above the site)
%   R  3x3 measurement covariance (p.dkf_R; with GPS altitude R(3,3) is
%      max(p.dkf_R(3,3), v_acc^2))
% H = [I3 0]; K = P H' (H P H' + R)^-1; x <- x + K (z - H x); P <- (I - K H) P.
H = [eye(3) zeros(3, 2)];
S = H * P * H' + R;
K = P * H' / S;
x = x + K * (z(:) - H * x);
P = (eye(5) - K * H) * P;
end
