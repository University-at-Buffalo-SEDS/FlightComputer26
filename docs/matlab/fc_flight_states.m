function [state, conf, t_launch, changed] = fc_flight_states(state, conf, hist, t, t_launch, p)
%FC_FLIGHT_STATES One step of the flight state machine (estimator_thread.c
%detect_*, with Velocity_Checks on as in FC_DEFAULTS).
%   state  2 Armed, 3 Launch, 4 Ascent, 5 Coast, 6 Apogee, 7 Descent (drogue),
%          8 Reefing (main), 9 Landed
%   conf   the confidence counter: +1 on a step meeting every condition, -1
%          (not below 0) on one that fails any (SPURIOUS_PENALTY); the
%          transition fires when it reaches the state's count; reset on entry
%   hist   p.history x 2 posterior [h v], row k+1 = svec(k) (k steps ago)
h = @(k) hist(k + 1, 1);  v = @(k) hist(k + 1, 2);
changed = false;
switch state
    case 2   % detect_boost -> Launch
        ok = abs(v(0)) >= p.launch_vel && abs(v(0)) > abs(v(2)) && abs(v(2)) > abs(v(4));
        need = p.launch_n;
    case 3   % detect_ascent -> Ascent
        ok = abs(v(0)) >= p.ascent_vel && abs(v(0)) > abs(v(3)) && h(0) > h(3) && h(3) > h(6);
        need = p.ascent_n;
    case 4   % detect_coast -> Coast: decelerating, and the burn time since Launch
        ok = v(0) < v(6);
        if ~ok, conf = max(conf - 1, 0); return; end
        conf = conf + 1;
        if t - t_launch >= p.coast_after_s && conf >= p.coast_n
            state = 5;  conf = 0;  changed = true;
        end
        return;
    case 5   % detect_apogee -> Apogee (the caller hands over to the descent filter)
        ok = abs(v(2)) <= p.apogee_vel && abs(v(0)) <= p.apogee_vel;
        need = p.apogee_n;
    case 6   % detect_descent -> Descent: fires the drogue
        ok = v(0) <= -p.descent_vel && h(0) < h(2) && h(1) < h(5) && h(4) < h(7);
        need = p.descent_n;
    case 7   % detect_reefing -> Reefing: fires the main
        ok = h(0) <= p.main_alt && h(0) < h(2) && h(2) < h(4);
        need = p.main_n;
    case 8   % detect_landed -> Landed
        ok = h(0) <= p.landed_alt && abs(v(0)) <= p.landed_vel && abs(v(4)) <= p.landed_vel && ...
             abs(h(0) - h(1)) <= p.alt_toler && abs(h(2) - h(6)) <= p.alt_toler && ...
             abs(v(0) - v(1)) <= p.vel_toler && abs(v(2) - v(6)) <= p.vel_toler;
        need = p.landed_n;
    otherwise
        return;
end
if ~ok, conf = max(conf - 1, 0); return; end
conf = conf + 1;
if conf >= need
    state = state + 1;  conf = 0;  changed = true;
    if state == 3, t_launch = t; end
end
end
