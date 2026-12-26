function t = lap_time(p, s, kappa, prov)
% LAP_TIME  Lap time [s] only, with the start the track type calls for.
%   t = lap_time(p, s, kappa, prov)      (s, kappa, prov from load_track)
%
% Closed track (endurance): a flying lap. Open course (autocross, accel):
% from rest at the start line. Same convention as run_lap_targets.
if prov.closed
    [~, t] = lap_sim(p, s, kappa, [], true);
else
    [~, t] = lap_sim(p, s, kappa, 0, false);
end
end
