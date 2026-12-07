%EXAMPLE_FC_FILTERS Run both FC filters on a recorded flight and plot them.
%
% The data/ folder holds one replayed flight (the 10 km nominal profile):
%   nominal_10k_inputs.csv    every sensor sample the firmware's filters got
%   nominal_10k_firmware.csv  the firmware's own estimate on those inputs
%                             (t_s, state, alt, vel, ...: igt_replay_host --trace)
%   nominal_10k_truth.csv     the simulated vehicle's true altitude and velocity
%
% Make your own inputs with the FC host replay (Linux, gcc -m32):
%   IGT_INPUTS=in.csv IGT_GPS_VEL=truth.csv IGT_GPS_SACC=0.3 IGT_GPS_VACC=3 \
%     python3 tools/igt_replay_host.py <IGT folder> --trace fw.csv
% and IGT_SILENT=baro:45:1e9,gps:45:1e9 (etc.) to take sensors out.
%
% To study a change: edit p (fc_filter_params) below, e.g.
%   p.imu_sigma = 1;  p.ekf_couple_accel_bias = true;
here = fileparts(mfilename('fullpath'));
in = load_fc_inputs(fullfile(here, 'data', 'nominal_10k_inputs.csv'));
p = fc_filter_params();
out = run_fc_filters(in, p);

fw = dlmread(fullfile(here, 'data', 'nominal_10k_firmware.csv'), ',', 1, 0);
tr = dlmread(fullfile(here, 'data', 'nominal_10k_truth.csv'), ',', 1, 0);

figure('Name', 'FC filters');
subplot(3, 1, 1);
plot(tr(:, 1), tr(:, 2), 'k--', fw(:, 1), fw(:, 3), out.t, out.h);
ylabel('altitude (m)');  legend('truth', 'firmware', 'MATLAB model');  grid on;
subplot(3, 1, 2);
plot(tr(:, 1), tr(:, 3), 'k--', fw(:, 1), fw(:, 4), out.t, out.v);
ylabel('vertical velocity (m/s)');  grid on;
subplot(3, 1, 3);
plot(out.t, out.b);
ylabel('bias (m/s^2)');  xlabel('time since Launch was accepted (s)');  grid on;
title('ascent: b_{az} (not corrected); descent: b_a of the IMU input');

ev = out.ev;
fprintf('MATLAB model: launch %.2f  coast %.2f  apogee %.2f  drogue %.2f  main %.2f  landed %.2f s\n', ...
        ev.launch, ev.coast, ev.apogee, ev.drogue, ev.main, ev.landed);
% The firmware on the same inputs (igt_replay_host): launch 10.68, coast 15.96,
% apogee 36.44, drogue 37.24, main 140.84, landed 211.56 s.
