function [x, P] = descent_kf_predict(x, P, dt, accel_in, have_imu, p)
%DESCENT_KF_PREDICT The descent prediction (kalman.c descent_predict_accel).
%   x         [lon; lat; h; v; b_a]
%   accel_in  vertical acceleration input |f| - g, m/s^2 (sensor input: the
%             mean specific force magnitude since the last step, less g)
%   have_imu  false: no input, the constant-velocity model
% x <- A x + B a with B = [0 0 dt^2/2 dt 0]' and the bias subtracted through
% A(3,5) = -dt^2/2, A(4,5) = -dt (only with the input);
% P <- A P A' + Q + B sigma_a^2 B'.
A = eye(5);  A(3, 4) = dt;
B = zeros(5, 1);
if have_imu
    A(3, 5) = -0.5 * dt^2;  A(4, 5) = -dt;
    B(3) = 0.5 * dt^2;  B(4) = dt;
else
    accel_in = 0;
end
x = A * x + B * accel_in;
P = A * P * A' + p.dkf_Q + B * p.imu_sigma^2 * B';
end
