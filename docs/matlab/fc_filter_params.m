function p = fc_filter_params()
%FC_FILTER_PARAMS Constants of the FC's two Kalman filters (Core/Inc/fcconfig.h,
%fccommon.h, kalman.c). Every value here is the firmware's; change one here to
%study it, and change it in fcconfig.h to fly it.

% Physics
p.g = 9.80665;                      % GRAVITY_SI, m/s^2

% Ascent EKF: x = [h; v; b_az; b_gx; b_gy; b_gz], quaternion q outside the state
p.ekf_Q = diag([1e-2, 1e-2, 1e-7, 1e-10, 1e-10, 1e-10]);   % per step
p.ekf_R_baro = 0.1;                 % EKF_BARO_VARIANCE, m^2
p.ekf_P0 = zeros(6);                % cleared at Launch (clear_shared_buffers)
p.ekf_bias0 = [0; 0; 0; 0];         % EKF_BIAS_ACCL_Z, EKF_BIAS_GYRO_X/Y/Z
% The firmware's F has only F(1,2) = dt: the bias states are never corrected
% (no coupling). Set true to study the observable model F(2,3) = -dt.
p.ekf_couple_accel_bias = false;

% Descent KF: x = [lon; lat; h; v; b_a] (b_a: bias of the IMU acceleration input)
p.dkf_Q = diag([1e-3, 1e-3, 1e-2, 1e-2, 1e-6]);  % TOLERANCE, DKF_TOLER, DESC_IMU_BIAS_Q
p.dkf_P0 = diag([1e-2, 1e-2, 1, 1, 0.25]);       % DKF_TOLER, 1, DESC_IMU_BIAS_P0
p.dkf_R = diag([1.2, 1.2, 0.05]);                % DKF_GPS_TRUST x2, DKF_BARO_TRUST
p.imu_sigma = 2.0;                  % DESC_IMU_SIGMA_MPS2: input noise (canopy swing)
p.imu_max = 15 * p.g;               % DESC_IMU_MAX_MPS2: larger samples not used
p.imu_fresh_s = 0.200;              % DESC_IMU_FRESH_MS

% GPS_NAV vertical velocity
p.vel_max_sacc = 2.0;               % GPS_VEL_MAX_SACC_MPS
p.vel_min_sigma = 0.5;              % GPS_VEL_MIN_SIGMA_MPS
p.vel_latency_s = 0.050;            % GPS_VEL_LATENCY_MS
p.gate_sigma = 4.0;                 % GPS_VEL_GATE_SIGMA
p.vel_gate_min = 15.0;              % GPS_VEL_GATE_MIN_MPS
p.ascent_vel_max = 100.0;           % GPS_ASCENT_VEL_MAX_MPS
p.vel_min_alt = 60.0;               % GPS_VEL_MIN_ALT_M (= LANDED_MAX_ALT)
p.agree_mps = 2.5;                  % GPS_VEL_AGREE_MPS
p.agree_timing_s = 0.15;            % GPS_VEL_AGREE_TIMING_S
p.agree_window_s = 1.0;             % GPS_VEL_WINDOW_MS
p.disagree_fixes = 10;              % GPS_VEL_DISAGREE_FIXES
p.reagree_fixes = 20;               % GPS_VEL_REAGREE_FIXES

% GPS altitude
p.alt_min_sigma = 3.0;              % GPS_ALT_MIN_SIGMA_M
p.alt_unknown_sigma = 10.0;         % GPS_ALT_UNKNOWN_SIGMA_M
p.alt_gate_min = 60.0;              % GPS_ALT_GATE_MIN_M
p.gps_max_vacc = 100.0;             % GPS_MAX_VACC_M
p.gps_fresh_s = 2.0;                % GPS_FRESH_MS

% Descent dead reckoning with barometer and GPS both out (deploy_backup.h):
% a fall-rate model biased fast, from the last measured state
p.dr_drogue_mps = 28.75;            % DR_DROGUE_MPS (25.0 x 1.15)
p.dr_main_mps = 7.7;                % DR_MAIN_MPS (6.7 x 1.15)
p.dr_max_mps = 150.0;               % DR_MAX_MPS
p.dr_decel_max = 2 * 9.80665;       % DR_DECEL_MAX: the latest apogee from a climb
p.dr_drogue_decel = 3 * 9.80665;    % DR_DROGUE_DECEL: an opening canopy slows the fall
p.dr_settle_s = 3.0;                % DR_DROGUE_SETTLE_MS: then the measured drogue rate
p.dr_substep_s = 0.040;             % DR_SUBSTEP_MS

% Estimator timing
p.history = 8;                      % STATE_HISTORY
p.step_s = 0.040;                   % EST_STEP_MS
p.silent_s = 0.200;                 % EST_SILENT_MS: a sensor this quiet is out

% State machine (fcconfig.h; counts are the confidence each transition needs)
p.launch_vel = 20.0;     p.launch_n = 3;     % LAUNCH_MIN_VEL, MIN_SAMP_LAUNCH
p.ascent_vel = 30.0;     p.ascent_n = 3;     % ASCENT_MIN_VEL
p.coast_after_s = 3.5;   p.coast_n = 3;      % MOTOR_BURN_TIME after Launch
p.apogee_vel = 4.0;      p.apogee_n = 4;     % APOGEE_MAX_VEL
p.descent_vel = 4.25;    p.descent_n = 4;    % DESCENT_MIN_VEL (drogue)
p.main_alt = 457.2;      p.main_n = 3;       % REEF_TARGET_ALT (main)
p.landed_alt = 60.0;     p.landed_vel = 1.0; p.landed_n = 36;
p.alt_toler = 2.0;       p.vel_toler = 1.5;  % ALT_TOLER, VEL_TOLER (Landed)
end
