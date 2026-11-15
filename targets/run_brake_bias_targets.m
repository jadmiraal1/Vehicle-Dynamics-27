function out = run_brake_bias_targets(p)
%RUN_BRAKE_BIAS_TARGETS Study for brake bias values
%   out = run_brake_bias_targets()


if nargin < 1 || isempty(p) % out = brake_bias_targets()
    p = vehicle_params(); 
end
vd_warn('reset'); 
here = vd_root();

ideal_p = p;
ideal_p.brake_model = 'ideal';

bias = 0.55:0.005:0.85;
V = linspace(3,p.v_max,5);

lateral_limits = [0 0.3 0.6 0.9]; %fraction of lateral limit reached
extra_bias = 0:0.01:0.05;

a_ideal = arrayfun(@(v) ax_limit(ideal_p, v, 'brake'), V);
a_fixed = zeros(numel(V), numel(bias)); %pre-allocation

fixed_p = p;
fixed_p.brake_model = 'fixed';
for j = 1:numel(bias)
    fixed_p.brake_bias_f = bias(j);
    a_fixed(:,j) = arrayfun(@(v) ax_limit(fixed_p, v, 'brake'), V);
end
[~,best_j] = max(a_fixed,[],2);
best_biases = bias(best_j);
[~,index] = max(a_ideal);
maxdecel_bias = best_biases(index); % max decel. at the highest braking


speed_cornerning_comb = numel(V)*numel(lateral_limits);
loss = zeros(size(extra_bias));
fails = zeros(size(extra_bias));

for k = 1:numel(extra_bias)
    q = p;
    q.brake_model = 'fixed';
    q.brake_bias_f = maxdecel_bias + extra_bias(k);
    loss(k) = 100 - (ax_limit(q,V(index),'brake')/a_ideal(index))*100; %cost of adding extra bias for safety
    for n = 1:numel(V)
        ay_lim = ay_limit(q,V(n));
        for r = 1:numel(lateral_limits)
            lim = lateral_limits(r);
            [~,locks] = ax_combined(q,V(n),lim*ay_lim, 'brake');
            if ~(strcmp(locks, 'front'))
                fails(k) = fails(k) +1; % if the front doesn't lock first ==> fail
            end
        end
    end
end
k_rec = find(fails == 0, 1);
if ~isempty(k_rec)
    reccomended_bias = maxdecel_bias + extra_bias(k_rec);
else
    [~,fail_idx] = min(fails);
    reccomended_bias = maxdecel_bias + extra_bias(fail_idx);
end

t_lap = zeros(1,3);
trk = '';
for nm = {'autocross', 'endurance'}
    f = fullfile(here, 'tracks', ['track_' nm{1} '.csv']);
    if isfile(f)
        trk = nm{1};
        break;
    end
end
if ~isempty(trk) && isfinite(reccomended_bias)
    [s,kappa,~,~,prov] = load_track(f);
    pA = p; 
    pA.brake_model = 'fixed'; 
    pA.brake_bias_f = maxdecel_bias;
    pB = p;
    pB.brake_model = 'fixed';
    pB.brake_bias_f = reccomended_bias;
    cases = {ideal_p,pA,pB};
    for c = 1:3
        t_lap(c) = lap_time(cases{c},s,kappa,prov);
    end
end
t_lap_data = zeros(1,numel(extra_bias));
for n = 1:numel(extra_bias)
    p_data = p;
    p_data.brake_model = 'fixed';
    p_data.brake_bias_f = maxdecel_bias + extra_bias(n);
    t_lap_data(n) = lap_time(p_data,s,kappa,prov);
end
% % File with results
% fid = fopen('brake_bias_study.txt','w');
% fprintf(fid, 'Brake Bias Study \t %s\n',p.car);
% fprintf(fid, 'Brake Bias \t Locks \t Lap time\n');
% for n = 1:numel(extra_bias)
%     if fails(n)
%         fprintf(fid, '%f \t %s \t %f\n',maxdecel_bias + extra_bias(n)...
%                                   ,'REAR',t_lap_data(n));
%     else
%         fprintf(fid, '%f \t %s \t %f\n',maxdecel_bias + extra_bias(n)...
%             ,'FRONT',t_lap_data(n));
%     end
% end
% fclose(fid);
vd_row('Bias used',sprintf('%f',p.brake_bias_f));
for k = 1:numel(extra_bias)
    if ~fails(k)
        locks = 'front';
    else
        locks = 'rear';
    end
    vd_row(sprintf('Bias %f (+%f extra)', maxdecel_bias + extra_bias(k)...
                    , extra_bias(k)),sprintf('%f %% below ideal',loss(k)),...
                        sprintf('front not first at %d of %d speed-cornering combs',fails(k),speed_cornerning_comb),locks);
end


fprintf(['Assumes: bias is the front share of brake force, fixed (no proportioning\n' ...
    '         valve, no fade). Each axle is one unit: the lightly loaded inside\n' ...
    '         front tire in a corner is not modelled on its own.\n' ...
    '         Provisional: tire grip scale %.2f, aero front share %.2f.\n'], ...
    p.mu_derate, p.aero_df_front);


out.maxdecel_bias = maxdecel_bias;
out.best_biases = best_biases;
out.a_ideal = a_ideal;
out.fails = fails;
out.loss = loss;
out.reccomended_bias = reccomended_bias;
out.t_lap = t_lap;

