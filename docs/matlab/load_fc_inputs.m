function in = load_fc_inputs(file)
%LOAD_FC_INPUTS Sensor inputs for run_fc_filters from a CSV with a header row:
%the FC host replay's IGT_INPUTS file (tools/igt_replay_host.py), or any file
%with the same columns (your own simulation, a flight log):
%  t_s, imu_new, ax, ay, az, gx, gy, gz, baro_new, baro_alt, gps_new, gps_alt,
%  vel_new, vel_d, s_acc, v_acc, vel_age_ms   [, gps_lon, gps_lat]
%Units: s, m/s^2 (specific force, body), deg/s, m above the pad, m above the
%launch site, m/s down positive, m/s, m, ms. Works in MATLAB and Octave.
fid = fopen(file, 'r');
if fid < 0, error('load_fc_inputs: cannot open %s', file); end
names = strsplit(strtrim(fgetl(fid)), ',');
fclose(fid);
d = dlmread(file, ',', 1, 0);
col = @(nm) d(:, find(strcmp(names, nm), 1));
in.t = col('t_s');
in.imu_new = col('imu_new') ~= 0;
in.accel = [col('ax') col('ay') col('az')];
in.gyro = [col('gx') col('gy') col('gz')];
in.baro_new = col('baro_new') ~= 0;
in.baro_alt = col('baro_alt');
in.gps_new = col('gps_new') ~= 0;
in.gps_alt = col('gps_alt');
in.vel_new = col('vel_new') ~= 0;
in.vel_d = col('vel_d');
in.s_acc = col('s_acc');
in.v_acc = col('v_acc');
in.vel_age_ms = col('vel_age_ms');
if any(strcmp(names, 'gps_lon'))
    in.gps_lon = col('gps_lon');  in.gps_lat = col('gps_lat');
end
end
