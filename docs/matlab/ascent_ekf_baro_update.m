function [x, P] = ascent_ekf_baro_update(x, P, baro_alt, p)
%ASCENT_EKF_BARO_UPDATE The barometer update (kalman.c ascent_update):
%H = [1 0 0 0 0 0], R = p.ekf_R_baro; K = P H' / (H P H' + R);
%x <- x + K (z - h); P <- (I - K H) P.
H = [1 0 0 0 0 0];
S = H * P * H' + p.ekf_R_baro;
K = P * H' / S;
x = x + K * (baro_alt - x(1));
P = (eye(6) - K * H) * P;
end
