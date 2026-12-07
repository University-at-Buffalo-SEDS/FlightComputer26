function [val, ok] = history_at(hist, col, age_s, step_s, p)
%HISTORY_AT The filter's value at a GPS fix's epoch (estimator_thread.c).
%   hist   p.history x 2 posterior history [h v], row 1 = this step, row k =
%          k-1 steps ago (svec(k-1))
%   col    1 altitude, 2 velocity
%   age_s  time since the fix arrived on the FC; the epoch is p.vel_latency_s
%          earlier still
back = (age_s + p.vel_latency_s) / step_s;
ok = back >= 0 && back <= p.history - 1;
val = NaN;
if ~ok, return; end
k = floor(back);  f = back - k;
a = hist(k + 1, col);
if k + 2 <= p.history, b = hist(k + 2, col); else, b = a; end
val = a * (1 - f) + b * f;
end
