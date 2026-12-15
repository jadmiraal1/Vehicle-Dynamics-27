function t = lap_time(p,s,kappa,prov)
%LAP_TIME Returns only time from lap sim for either a closed or open track
%   Detailed explanation goes here

if prov.closed
    [~,t] = lap_sim(p,s,kappa,[],true);
else
    [~,t] = lap_sim(p,s,kappa,[],false);
end


end