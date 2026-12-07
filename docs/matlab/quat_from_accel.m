function q = quat_from_accel(accel)
%QUAT_FROM_ACCEL Initial attitude from the pad's specific force (kalman.c
%kalman_monitor_initialize + euler_to_quat): roll from atan2(ay, az), pitch from
%atan2(-ax, |[ay az]|), yaw 0. q = [q0; q1; q2; q3], scalar first.
phi = atan2(accel(2), accel(3));
theta = atan2(-accel(1), hypot(accel(2), accel(3)));
psi = 0;
c = cos([phi theta psi] / 2);  s = sin([phi theta psi] / 2);
q = [c(1)*c(2)*c(3) + s(1)*s(2)*s(3);
     s(1)*c(2)*c(3) - c(1)*s(2)*s(3);
     c(1)*s(2)*c(3) + s(1)*c(2)*s(3);
     c(1)*c(2)*s(3) - s(1)*s(2)*c(3)];
q = q / norm(q);
end
