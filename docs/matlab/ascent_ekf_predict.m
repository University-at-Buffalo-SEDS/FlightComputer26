function [x, P, q, a_vert] = ascent_ekf_predict(x, P, q, gyro_dps, accel_mps2, dt, p)
%ASCENT_EKF_PREDICT The ascent filter's prediction on an IMU sample
%(kalman.c ascent_predict).
%   x           [h; v; b_az; b_gx; b_gy; b_gz]  (m, m/s, m/s^2, rad/s)
%   q           attitude quaternion [q0; q1; q2; q3], body to earth
%   gyro_dps    body rates [gx gy gz], deg/s  (sensor input)
%   accel_mps2  specific force [ax ay az], m/s^2 (sensor input)
% Attitude: q <- q + dt/2 * Omega(w - b_g) * q, renormalised (first order).
% Vertical: a_vert = third row of R(q) . accel; h <- h + dt v;
%           v <- v + dt (a_vert - b_az - g). Biases constant.
% Covariance: P <- F P F' + Q with F = I, F(1,2) = dt.
w = deg2rad(gyro_dps(:)) - x(4:6);
O = [ 0    -w(1) -w(2) -w(3);
      w(1)  0     w(3) -w(2);
      w(2) -w(3)  0     w(1);
      w(3)  w(2) -w(1)  0   ];
q = q + 0.5 * dt * O * q;
q = q / norm(q);
r13 = 2 * (q(2)*q(4) - q(1)*q(3));
r23 = 2 * (q(3)*q(4) + q(1)*q(2));
r33 = 1 - 2 * (q(2)^2 + q(3)^2);
a_vert = r13 * accel_mps2(1) + r23 * accel_mps2(2) + r33 * accel_mps2(3);
h = x(1) + dt * x(2);
v = x(2) + dt * (a_vert - x(3) - p.g);
x(1) = h;  x(2) = v;
F = eye(6);  F(1, 2) = dt;
if p.ekf_couple_accel_bias, F(2, 3) = -dt; end
P = F * P * F' + p.ekf_Q;
end
