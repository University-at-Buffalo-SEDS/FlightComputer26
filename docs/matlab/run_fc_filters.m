function out = run_fc_filters(in, p)
%RUN_FC_FILTERS Both FC filters and the flight states on recorded sensor inputs.
%   in   struct of column vectors, one row per moment with any new sample
%        (load_fc_inputs reads the replay's IGT_INPUTS CSV into this):
%          t           s since Launch was accepted
%          imu_new     1: accel/gyro below are a new IMU sample
%          accel       N x 3 specific force, m/s^2 (body)
%          gyro        N x 3 rates, deg/s (body)
%          baro_new    1: baro_alt is a new barometer sample
%          baro_alt    m above the pad
%          gps_new     1: gps_alt (and gps_lon/gps_lat if present) is a new fix
%          gps_alt     GPS altitude above the launch site, m
%          vel_new     1: vel_d is a new GPS_NAV velocity
%          vel_d       GPS vertical velocity, m/s DOWN positive (as GPS_NAV)
%          s_acc       reported speed accuracy, m/s (<= 0: unknown)
%          v_acc       reported vertical accuracy, m (<= 0: unknown)
%          vel_age_ms  arrival delay after the fix epoch (the FC assumes
%                      p.vel_latency_s; this is the true one, for the replay)
%   p    fc_filter_params() (default)
%   out  per step: t, phase (1 ascent EKF, 2 ascent baro-only, 3 descent),
%        state (fc_flight_states numbering), h, v, b (ascent b_az or descent
%        b_a), and event times out.ev.(launch, ascent, coast, apogee, drogue,
%        main, landed).
%
% What this models: the filter mathematics exactly as the firmware (kalman.c)
% and the estimator's choice of measurements (estimator_thread.c): which
% sensor feeds which filter in each phase, the GPS velocity and altitude
% updates with their delayed innovations, gates and the barometer
% cross-check, the IMU input to the descent filter, and the fallbacks when a
% sensor goes silent (no sample for p.silent_s).
% Also the fall-rate dead reckoning with barometer and GPS both out
% (deploy_backup.c; the barometer's ballistic bound on a climb is left out).
% Not modelled: the plausibility verdicts on wild-but-present samples
% (sensor_plausibility.c: spikes, stuck sensors), the backup drogue timer,
% Vigilant mode and the break-up detector, and the estimator's short sleeps after Launch and Apogee.
% The firmware runs single precision; this runs double.
if nargin < 2, p = fc_filter_params(); end
n = numel(in.t);
if ~isfield(in, 'gps_lon'), in.gps_lon = zeros(n, 1); in.gps_lat = zeros(n, 1); end

% --- filter state ---
x = [0; 0; p.ekf_bias0];           % ascent EKF
P = p.ekf_P0;
q = [1; 0; 0; 0];
hist = zeros(p.history, 2);        % posterior [h v], row 1 newest
phase = 1;  state = 2;             % Armed (the replay starts at Launch accepted, on the pad)
t_launch = NaN;
pending = false;  t_pred = NaN;  t_step = in.t(1);  dt_last = p.step_s;
t_prev_pred = NaN;                 % the ascent prediction's dt: since the last one (timer_exchange)
last_baro = in.t(1);  last_imu = in.t(1);  last_fix = -Inf;  last_vel = -Inf;
vel_used_t = -Inf;  alt_used_t = -Inf;  step_used_t = -Inf;  desc_used_t = -Inf;
imu_sum = 0;  imu_cnt = 0;  imu_last_a = 0;  imu_have = false;  imu_last_t = -Inf;
conf = 0;                          % the state machine's confidence counter
xv = struct('distrusted', false, 'streak', 0, 'gt', [], 'gv', [], 'bt', [], 'bh', []);
cur = struct('vel_d', NaN, 's_acc', -1, 'v_acc', -1, 'alt', NaN, 'lon', 0, 'lat', 0, ...
             'baro', NaN, 'rx', -Inf);
ev = struct('launch', NaN, 'ascent', NaN, 'coast', NaN, 'apogee', NaN, 'drogue', NaN, 'main', NaN, 'landed', NaN);
o = zeros(n, 6);  m = 0;
q_init = false;
dr = struct('ref_h', 0, 'ref_v', 0, 'ref_t', -Inf, 'active', false, 'h', 0, 'fall', 0, ...
            'rate', 0, 'last_t', 0, 'climb_until', 0);

for r = 1:n
    t = in.t(r);
    imu_out = (t - last_imu) >= p.silent_s;
    % ---- samples arrive ----
    if in.vel_new(r)
        cur.vel_d = in.vel_d(r);  cur.s_acc = in.s_acc(r);  cur.v_acc = in.v_acc(r);
        cur.rx = t;  last_vel = t;
    end
    if in.gps_new(r)
        cur.alt = in.gps_alt(r);  cur.lon = in.gps_lon(r);  cur.lat = in.gps_lat(r);
        last_fix = t;
        if ~in.vel_new(r) && ~any(in.vel_new), cur.rx = t; end
    end
    hold_now = false;
    if in.imu_new(r)
        last_imu = t;  imu_out = false;
        if ~q_init, q = quat_from_accel(in.accel(r, :)); q_init = true; end
        if phase == 1
            if pending
                % No barometer sample since the prediction: the stage still
                % waits for one, so this IMU sample is dropped and the
                % timeout steps on the prediction alone (ascent_hold).
                hold_now = true;
            else
                dt = t - t_prev_pred;  if ~(dt > 0), dt = p.step_s; end
                t_prev_pred = t;
                [x, P, q] = ascent_ekf_predict(x, P, q, in.gyro(r, :), in.accel(r, :), dt, p);
                pending = true;  t_pred = t;  dt_last = dt;
            end
        elseif phase == 3
            mag = norm(in.accel(r, :));
            if mag <= p.imu_max, imu_sum = imu_sum + mag; imu_cnt = imu_cnt + 1; imu_last_t = t; end
        end
    end
    if phase == 1 && imu_out, phase = 2; pending = false; end
    if phase == 2 && ~imu_out && in.imu_new(r), phase = 1; end
    stepped = false;

    % ---- ascent EKF: the update on a barometer sample (or the hold) ----
    if phase == 1 && pending && (in.baro_new(r) || hold_now)
        if in.baro_new(r)
            [x, P] = ascent_ekf_baro_update(x, P, in.baro_alt(r), p);
            last_baro = t;  xv = note_baro(xv, t, in.baro_alt(r), p);
        end
        pending = false;
        [hist, t_step] = push(hist, x, t);
        baro_ok = (t - last_baro) < p.silent_s;
        if state == 5 && abs(x(2)) <= p.ascent_vel_max
            [y, var, ok, xv, vel_used_t] = gps_vel_innovation(hist, xv, cur, vel_used_t, t, dt_last, baro_ok, p);
            if ok
                [x, P] = kf_scalar_update(x, P, 2, y, var, p.vel_gate_min, p);
                hist(1, :) = [x(1) x(2)];
            end
            if ~baro_ok
                [x, P, hist, alt_used_t] = gps_alt(x, P, hist, cur, last_fix, alt_used_t, t, dt_last, p);
            end
        end
        stepped = true;
    end

    % ---- ascent, IMU silent: steps on the barometer, or on GPS fixes ----
    if phase == 2 && (in.baro_new(r) || (in.gps_new(r) && (t - last_baro) >= p.silent_s))
        dt = t - t_step;  if dt <= 0, dt = p.step_s; end
        span = dt * (p.history - 1);
        h = hist(1, 1);  v = hist(1, 2);
        if in.baro_new(r)
            h = in.baro_alt(r);  v = (h - hist(p.history - 1, 1)) / span;  last_baro = t;
            xv = note_baro(xv, t, h, p);
        else
            h = h + v * dt;
        end
        [ok, gv, gvar] = gps_velocity_ok(cur, xv, p);
        if ok && cur.rx ~= step_used_t
            step_used_t = cur.rx;
            age = t - cur.rx + p.vel_latency_s;
            if in.baro_new(r)
                tvar = 2 * p.ekf_R_baro / span^2;
                if state == 5 && abs(v) <= p.ascent_vel_max
                    v = (v * gvar + gv * tvar) / (gvar + tvar);
                end
            else
                v = gv;
                [aok, galt] = gps_altitude_ok(cur, last_fix, t, p);
                if aok && age >= 0 && age < 1, h = galt + gv * age; end
            end
        end
        x(1) = h;  x(2) = v;  dt_last = dt;
        [hist, t_step] = push(hist, x, t);
        stepped = true;
    end

    % ---- descent: a step on each barometer sample; with the barometer
    % silent, one every p.step_s (the estimator's timeout) ----
    if phase == 3 && (in.baro_new(r) || ((t - last_baro) >= p.silent_s && (t - t_step) >= p.step_s - 1e-9))
        dt = t - t_step;  if dt <= 0, dt = p.step_s; end
        if imu_cnt > 0
            imu_last_a = imu_sum / imu_cnt - p.g;  imu_sum = 0;  imu_cnt = 0;  imu_have = true;
        end
        final_approach = state >= 8 && hist(1, 1) <= p.vel_min_alt;
        use_imu = imu_have && (t - imu_last_t) < p.imu_fresh_s && state < 9 && ~final_approach;
        [x, P] = descent_kf_predict(x, P, dt, imu_last_a, use_imu, p);
        baro_ok = in.baro_new(r) || (t - last_baro) < p.silent_s;
        gps_ok = (t - last_fix) < p.gps_fresh_s && (cur.v_acc <= 0 || cur.v_acc <= p.gps_max_vacc);
        if in.baro_new(r)
            last_baro = t;  cur.baro = in.baro_alt(r);  xv = note_baro(xv, t, cur.baro, p);
            [x, P] = descent_kf_update(x, P, [cur.lon; cur.lat; cur.baro], p.dkf_R, p);
            measured = true;
            dr = dr_trust(dr, t, x(3), x(4));
        elseif gps_ok
            if cur.rx ~= desc_used_t           % each fix once; between fixes the prediction
                desc_used_t = cur.rx;
                R = p.dkf_R;  if cur.v_acc > 0, R(3, 3) = max(R(3, 3), cur.v_acc^2); end
                [x, P] = descent_kf_update(x, P, [cur.lon; cur.lat; cur.alt], R, p);
            end
            measured = true;
            dr = dr_trust(dr, t, x(3), x(4));
        else
            % Barometer and GPS both out: the fall-rate model, not the IMU
            % (descent_dead_reckon; the covariance keeps the prediction's).
            measured = false;
            [x(3), x(4), dr] = dr_step(dr, t, ev, p);
        end
        [hist, t_step] = push(hist, x(3:4), t);
        if measured && ~(state >= 8 && x(3) <= p.vel_min_alt)
            [y, var, ok, xv, vel_used_t] = gps_vel_innovation(hist, xv, cur, vel_used_t, t, dt, baro_ok, p);
            if ok
                [x, P] = kf_scalar_update(x, P, 4, y, var, p.vel_gate_min, p);
                hist(1, :) = [x(3) x(4)];
            end
        end
        dt_last = dt;
        stepped = true;
    end
    if ~stepped, continue; end

    % ---- flight states (evaluate_rocket_state) ----
    [state, conf, t_launch, changed] = fc_flight_states(state, conf, hist, t, t_launch, p);
    if changed
        names = {'', '', 'launch', 'ascent', 'coast', 'apogee', 'drogue', 'main', 'landed'};
        ev.(names{state}) = t;
        if state == 6                           % Apogee: descent_initialize
            phase = 3;
            x = [0; 0; hist(1, 1); hist(1, 2); 0];  P = p.dkf_P0;
            imu_sum = 0; imu_cnt = 0; imu_have = false;
        end
    end
    if phase == 3, h = x(3); v = x(4); b = x(5); else, h = x(1); v = x(2); b = x(3); end
    m = m + 1;  o(m, :) = [t, phase, state, h, v, b];
end
o = o(1:m, :);
out = struct('t', o(:, 1), 'phase', o(:, 2), 'state', o(:, 3), 'h', o(:, 4), 'v', o(:, 5), ...
             'b', o(:, 6), 'ev', ev);
end

% ======================================================================
function dr = dr_trust(dr, t, h, v)
%A measured descent state: the dead reckoning restarts from here.
dr.ref_h = h;  dr.ref_v = v;  dr.ref_t = t;  dr.active = false;
end

function [h, v, dr] = dr_step(dr, t, ev, p)
%deploy_backup.c backup_dr_step: from the last measured state, fall at the
%drogue rate (the measured one once the drogue has settled, if faster), slowing
%at p.dr_drogue_decel when a canopy opens, accelerating at g with none.
if ~dr.active
    dr.h = dr.ref_h;  dr.fall = min(max(-dr.ref_v, 0), p.dr_max_mps);
    dr.rate = p.dr_drogue_mps;
    if ~isnan(ev.drogue) && isnan(ev.main) && dr.ref_t >= ev.drogue + p.dr_settle_s && -dr.ref_v > p.dr_drogue_mps
        dr.rate = min(-dr.ref_v, p.dr_max_mps);
    end
    dr.last_t = dr.ref_t;
    dr.climb_until = dr.ref_t + max(dr.ref_v, 0) / p.dr_decel_max;
    dr.active = true;
end
while t - dr.last_t > 1e-9
    hstep = min(t - dr.last_t, p.dr_substep_s);
    dr.last_t = dr.last_t + hstep;
    if dr.last_t < dr.climb_until, continue; end
    if ~isnan(ev.main) && dr.last_t >= ev.main
        dr.fall = max(dr.fall - p.dr_drogue_decel * hstep, p.dr_main_mps);
    elseif ~isnan(ev.drogue) && dr.last_t >= ev.drogue
        dr.fall = max(dr.fall - p.dr_drogue_decel * hstep, dr.rate);
    else
        dr.fall = min(dr.fall + p.g * hstep, p.dr_max_mps);
    end
    dr.h = dr.h - dr.fall * hstep;
    if dr.h <= 0, dr.h = 0; dr.fall = 0; end
end
h = dr.h;  v = -dr.fall;
end

function [hist, t_step] = push(hist, x, t)
hist = [x(1) x(2); hist(1:end-1, :)];
t_step = t;
end

function xv = note_baro(xv, t, h, p)
xv.bt(end+1) = t;  xv.bh(end+1) = h;
keep = xv.bt > t - 2 * p.agree_window_s;  xv.bt = xv.bt(keep);  xv.bh = xv.bh(keep);
end

function [ok, v, var] = gps_velocity_ok(cur, xv, p)
%The fix's vertical velocity (up positive) and variance, if usable.
ok = ~xv.distrusted && cur.s_acc > 0 && cur.s_acc <= p.vel_max_sacc && ~isnan(cur.vel_d);
v = -cur.vel_d;
var = max(cur.s_acc, p.vel_min_sigma)^2;
end

function [ok, alt, var] = gps_altitude_ok(cur, last_fix, t, p)
ok = (t - last_fix) < p.gps_fresh_s && ~isnan(cur.alt) && (cur.v_acc <= 0 || cur.v_acc <= p.gps_max_vacc);
alt = cur.alt;
if cur.v_acc > 0, s = max(cur.v_acc, p.alt_min_sigma); else, s = p.alt_unknown_sigma; end
var = s^2;
end

function [y, var, ok, xv, used_t] = gps_vel_innovation(hist, xv, cur, used_t, t, dt, baro_ok, p)
%The GPS vertical velocity measurement (estimator_thread.c
%gps_velocity_update): each fix once; cross-checked against the barometer's
%trend while the barometer is trusted; the innovation against the filter's
%velocity at the fix epoch. ok: apply y (variance var) to the velocity state.
y = NaN;  var = NaN;  ok = false;
if isnan(cur.vel_d) || cur.rx == used_t, return; end
if ~(cur.s_acc > 0 && cur.s_acc <= p.vel_max_sacc), return; end
used_t = cur.rx;
xv.gt(end+1) = cur.rx;  xv.gv(end+1) = -cur.vel_d;
keep = xv.gt > cur.rx - 2 * p.agree_window_s;  xv.gt = xv.gt(keep);  xv.gv = xv.gv(keep);
if baro_ok
    wb = xv.bt > cur.rx - p.agree_window_s & xv.bt <= cur.rx;
    wg = xv.gt > cur.rx - p.agree_window_s & xv.gt <= cur.rx;
    if nnz(wb) >= 3 && nnz(wg) >= 1
        c = polyfit(xv.bt(wb) - cur.rx, xv.bh(wb), 1);
        acc = abs(hist(1, 2) - hist(end, 2)) / (dt * (p.history - 1));
        agree = abs(mean(xv.gv(wg)) - c(1)) <= p.agree_mps + p.agree_timing_s * acc;
        if agree == xv.distrusted, xv.streak = xv.streak + 1; else, xv.streak = 0; end
        if (xv.distrusted && xv.streak >= p.reagree_fixes) || (~xv.distrusted && xv.streak >= p.disagree_fixes)
            xv.distrusted = ~xv.distrusted;  xv.streak = 0;
        end
    end
end
if xv.distrusted, return; end
[then, hok] = history_at(hist, 2, t - cur.rx, dt, p);
if ~hok, return; end
y = -cur.vel_d - then;
var = max(cur.s_acc, p.vel_min_sigma)^2;
ok = true;
end

function [x, P, hist, used_t] = gps_alt(x, P, hist, cur, last_fix, used_t, t, dt, p)
%GPS altitude in the climb with the barometer out (gps_altitude_update).
if cur.rx == used_t, return; end
[ok, alt, var] = gps_altitude_ok(cur, last_fix, t, p);
if ~ok, return; end
used_t = cur.rx;
[then, hok] = history_at(hist, 1, t - cur.rx, dt, p);
if ~hok, return; end
[x, P] = kf_scalar_update(x, P, 1, alt - then, var, p.alt_gate_min, p);
hist(1, :) = [x(1) x(2)];
end
