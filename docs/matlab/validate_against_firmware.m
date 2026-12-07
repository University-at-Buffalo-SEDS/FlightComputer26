function r = validate_against_firmware(inputs_csv, firmware_csv)
%VALIDATE_AGAINST_FIRMWARE Run the model on a replay's inputs and compare it
%with the firmware's own estimate on the same inputs.
%   inputs_csv    IGT_INPUTS file from tools/igt_replay_host.py
%   firmware_csv  that run's --trace file (t_s, state, alt, vel, ...)
%   r             flight-state times of both, and the altitude and velocity
%                 differences in the climb and the descent
% With no arguments it uses data/nominal_10k_*.csv.
here = fileparts(mfilename('fullpath'));
if nargin < 2
    inputs_csv = fullfile(here, 'data', 'nominal_10k_inputs.csv');
    firmware_csv = fullfile(here, 'data', 'nominal_10k_firmware.csv');
end
out = run_fc_filters(load_fc_inputs(inputs_csv));
fw = dlmread(firmware_csv, ',', 1, 0);
ft = fw(:, 1);  fs = fw(:, 2);  fa = fw(:, 3);  fv = fw(:, 4);
names = {'launch', 'ascent', 'coast', 'apogee', 'drogue', 'main', 'landed'};
r.model = zeros(1, 7);  r.firmware = zeros(1, 7);
for k = 1:7
    r.model(k) = out.ev.(names{k});
    i = find(fs >= k + 2, 1);
    if isempty(i), r.firmware(k) = NaN; else, r.firmware(k) = ft(i); end
end
fprintf('%-8s %9s %9s\n', 'state', 'model', 'firmware');
for k = 1:7, fprintf('%-8s %9.2f %9.2f\n', names{k}, r.model(k), r.firmware(k)); end
ia = interp1(ft, fa, out.t, 'linear', NaN);  iv = interp1(ft, fv, out.t, 'linear', NaN);
parts = {'climb', out.phase < 3; 'descent', out.phase == 3};
for k = 1:2
    m = parts{k, 2} & ~isnan(ia);
    da = out.h(m) - ia(m);  dv = out.v(m) - iv(m);
    r.(parts{k, 1}) = [sqrt(mean(da.^2)) max(abs(da)) sqrt(mean(dv.^2)) max(abs(dv))];
    fprintf('%-8s altitude RMS %.3f m (max %.3f), velocity RMS %.4f m/s (max %.3f)\n', ...
            parts{k, 1}, r.(parts{k, 1}));
end
end
