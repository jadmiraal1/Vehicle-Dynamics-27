function out = run_brake_bias_targets(p)
% RUN_BRAKE_BIAS_TARGETS  Choose a fixed brake bias: the front share of brake
% TORQUE, which is what the balance bar sets.
%
%   out = run_brake_bias_targets()     the active car (vd_car / cars/config_<CAR>.m)
%   out = run_brake_bias_targets(p)    an explicit params struct (build with vd_set)
%
% THE IDEA
% Pressing the pedal harder raises braking on both axles in a fixed ratio
% (the bias). Each axle can only take so much before its tires lock or slide,
% and that limit moves with speed (downforce) and with how hard the car is
% already braking (weight moves forward). Whichever axle reaches its limit
% first decides what happens:
%   front first  the car pushes straight on: safe, the driver can release.
%   rear first   the rear slides and the car can spin: what we must avoid.
% So the bias must put the FRONT first everywhere the car brakes:
%   - in a straight line, at every speed;
%   - while cornering (trail braking): the rear tires are already busy
%     holding the corner, so less rear brake force pushes them over.
% Too much front bias wastes braking (the rear has grip it never uses), so
% we want the LEAST front bias that is safe everywhere, plus a margin for
% what we do not know yet.
%
% WHAT IT DOES
%  1. For each speed and cornering level, find the smallest bias at which
%     the brakes cannot push the rear over first (bisection on the bias).
%     The largest of these, up to DESIGN_LAT of cornering, is the smallest
%     bias that is safe everywhere the bias can make a difference.
%  2. Repeat for the uncertain inputs moved to the ends of their likely
%     range (UNCERTAIN below). The recommendation covers all of them and is
%     rounded UP to the balance-bar step.
%  3. Report what that costs against ideal braking: deceleration at each
%     speed, and autocross lap time.
%
% NOT A BIAS PROBLEM
% Hard in a corner, braking moves weight off the rear until the rear cannot
% hold the corner even with NO rear brake force ('rear_lat' from
% ax_combined). That is trail-brake oversteer from the car's balance (weight
% split, LLTD, aero), and no bias fixes it. It is listed, not used to choose
% the bias.
%
% See brake_split for how a torque split becomes tire forces.

if nargin < 1 || isempty(p), p = vehicle_params(); end
vd_warn('reset');
here = vd_root();

% ---- Study settings ------------------------------------------------------
V_LIST   = linspace(3, p.v_max, 8);   % speeds checked [m/s]
LAT_FRAC = [0 0.3 0.6 0.9];           % cornering, as a fraction of the lateral limit there
DESIGN_LAT = 0.3;   % CHOICE: the bias must keep the front first up to this much cornering
                    % (light trail braking into a corner). TR27, Dec 2026:
                    %   design to  0 %  -> 0.710, autocross +0.082 s vs ideal
                    %   design to 30 %  -> 0.725, autocross +0.084 s
                    %   design to 60 %  -> 0.790, autocross +0.135 s
                    % 30 % costs almost nothing over straight-line-only. Revisit with
                    % driver feedback: entry oversteer on track -> raise it.
                    % Hard in a corner (90 %) the rear runs out of grip from weight
                    % transfer at ANY bias (rear first at every bias 0.70-0.90; the
                    % braking limit moves only 0.51 -> 0.54 g), so bias is not the lever
                    % there. Those cases are reported below, not designed to.
BIAS_TOL = 0.002;                     % bisection resolution on the bias [-]
BIAS_STEP = 0.005;                    % balance-bar setting resolution [-] CHOICE
% Inputs that are not measured yet, moved to the ends of an ASSUMED range.
% Replace the ranges once the values are measured.
UNCERTAIN = {
    'CG height +10 %',        'h_cg',          1.10 * p.h_cg
    'CG height -10 %',        'h_cg',          0.90 * p.h_cg
    'Aero front share +0.05', 'aero_df_front', p.aero_df_front + 0.05
    'Aero front share -0.05', 'aero_df_front', p.aero_df_front - 0.05
    'Grip scale +15 %',       'mu_derate',     1.15 * p.mu_derate
    'Grip scale -15 %',       'mu_derate',     0.85 * p.mu_derate
};

pf = p;  pf.brake_model = 'fixed';
pid = p;  pid.brake_model = 'ideal';

% ---- 1. Smallest safe bias, nominal car --------------------------------
b_req = required_bias(pf, V_LIST, LAT_FRAC, BIAS_TOL);
jd = LAT_FRAC <= DESIGN_LAT + 1e-9;               % columns the bias is designed to
bd = b_req(:, jd);
b_nom = max(bd(:));
[iv, il] = ind2sub(size(bd), find(bd == b_nom, 1));

% ---- 2. Same, for each uncertain input ----------------------------------
nU = size(UNCERTAIN, 1);
b_unc = nan(nU, 1);  where_unc = cell(nU, 1);
for u = 1:nU
    q = vd_set(pf, UNCERTAIN{u,2}, UNCERTAIN{u,3});
    bu = required_bias(q, V_LIST, LAT_FRAC(jd), BIAS_TOL);
    b_unc(u) = max(bu(:));
    [a1, a2] = ind2sub(size(bu), find(bu == b_unc(u), 1));
    where_unc{u} = sprintf('%.1f m/s, %.0f %% lat', V_LIST(a1), 100*LAT_FRAC(a2));  % designed columns come first
end
b_rec = ceil(max([b_nom; b_unc]) / BIAS_STEP - 1e-9) * BIAS_STEP;

% ---- 3. What the recommended bias costs ---------------------------------
pr = pf;  pr.brake_model = 'fixed';  pr.brake_bias_f = b_rec;
nV = numel(V_LIST);
a_ideal = zeros(1, nV);  a_rec = zeros(1, nV);  tire_share = zeros(1, nV);
lim_rec = cell(nV, numel(LAT_FRAC));
for i = 1:nV
    v = V_LIST(i);
    a_ideal(i) = ax_limit(pid, v, 'brake');
    a_rec(i)   = ax_limit(pr, v, 'brake');
    % Tire-force front share this torque split gives at that deceleration
    R = road_loads(pr, v);
    [~, ~, Fx] = brake_split(pr, R, a_rec(i)*p.g, inf, inf, R.F_ext);
    tire_share(i) = Fx(1) / sum(Fx);
    ay = ay_limit(pr, v);
    for j = 1:numel(LAT_FRAC)
        [a_ij, lim_rec{i,j}] = ax_combined(pr, v, LAT_FRAC(j)*ay, 'brake');
        if any(strcmp(lim_rec{i,j}, {'rear','rear_lat'})) && ...
           a_ij >= balance_limit(pr, v, LAT_FRAC(j)*ay) - 1e-3
            lim_rec{i,j} = 'balance';           % rear gave out, but not from its brakes
        end
    end
end
loss_pct = 100 * (1 - a_rec ./ a_ideal);
n_lat = sum(strcmp(lim_rec(:), 'balance'));
n_rearbrake = sum(strcmp(lim_rec(:), 'rear'));

% Autocross lap time, ideal vs recommended (open course from rest).
t_ideal = NaN;  t_rec = NaN;
f = fullfile(here, 'tracks', 'track_autocross.csv');
if isfile(f)
    [s, kap, ~, ~, prov] = load_track(f);
    t_ideal = lap_time(pid, s, kap, prov);
    t_rec   = lap_time(pr, s, kap, prov);
end

% ---- Report ---------------------------------------------------------------
fprintf('\nBrake bias - %s  (front share of brake TORQUE; axle model, fixed split)\n', p.car);

fprintf('\n  Smallest safe bias at each speed (rear must not reach its limit first)\n');
fprintf('    speed    ideal decel   cornering at %%of lateral limit:\n');
fprintf('    [m/s]        [g]     %s\n', sprintf('   %3.0f %%  ', 100*LAT_FRAC));
fprintf('    designed to cornering up to %.0f %%; columns beyond are for information\n', 100*DESIGN_LAT);
for i = 1:nV
    fprintf('    %5.1f      %5.2f     %s\n', V_LIST(i), a_ideal(i), ...
        sprintf('   %5.3f  ', b_req(i,:)));
end
fprintf(['    (0.000 = the brakes never take the rear first there, whatever the bias.\n' ...
         '     Hard in a corner the rear can still give out from weight transfer\n' ...
         '     alone: that is the balance limit, counted below, not a bias problem.)\n']);

fprintf('\n');
vd_row('Smallest safe bias, nominal car', sprintf('%.3f', b_nom), ...
       sprintf('%.1f m/s, %.0f %% lat', V_LIST(iv), 100*LAT_FRAC(il)));
for u = 1:nU
    vd_row(['  with ' UNCERTAIN{u,1}], sprintf('%.3f', b_unc(u)), where_unc{u});
end
vd_row('Recommended bias (torque, front)', sprintf('%.3f', b_rec), ...
       sprintf('margin %+.3f', b_rec - b_nom));
if isfield(p, 'brake_bias_f') && isfinite(p.brake_bias_f)
    st = '';
    if p.brake_bias_f < b_rec - 1e-9, st = 'BELOW RECOMMENDED'; end
    vd_row('Bias in config', sprintf('%.3f', p.brake_bias_f), '', st);
end
vd_row('  = tire-force front share', sprintf('%.3f-%.3f', min(tire_share), max(tire_share)), ...
       'rotor + wheel inertia');

fprintf('\n  Cost of the recommended bias in a straight line (vs ideal split)\n');
for i = 1:nV
    vd_row(sprintf('  %.1f m/s', V_LIST(i)), sprintf('%.3f g', a_rec(i)), ...
           sprintf('%.1f %% below ideal', loss_pct(i)));
end
if isfinite(t_rec)
    vd_row('Autocross lap, ideal split', sprintf('%.3f s', t_ideal));
    vd_row('Autocross lap, recommended bias', sprintf('%.3f s', t_rec), ...
           sprintf('%+.3f s', t_rec - t_ideal));
else
    vd_row('Autocross lap', 'skipped', 'tracks/track_autocross.csv not found');
end
nd = numel(lim_rec(:, jd));
n_rb_design = sum(sum(strcmp(lim_rec(:, jd), 'rear')));
vd_row('Ended by the rear brakes, designed range', sprintf('%d of %d', n_rb_design, nd), ...
       'at the recommended bias', ifelse(n_rb_design == 0, 'OK', 'CHECK'));
for j = find(~jd)
    for i = 1:nV
        if strcmp(lim_rec{i,j}, 'rear')
            q = pr;  q.brake_bias_f = 1;
            ay = ay_limit(pr, V_LIST(i));
            a_r = ax_combined(pr, V_LIST(i), LAT_FRAC(j)*ay, 'brake');
            a_1 = ax_combined(q,  V_LIST(i), LAT_FRAC(j)*ay, 'brake');
            vd_row(sprintf('  %.0f %% lat, %.1f m/s: rear goes first', 100*LAT_FRAC(j), V_LIST(i)), ...
                   sprintf('%.3f g', a_r), sprintf('all-front %.3f g', a_1), 'INFO');
        end
    end
end
vd_row('Cases ended by balance, not bias', sprintf('%d of %d', n_lat, numel(lim_rec)), ...
       'rear out of grip at any bias; see run_balance_targets');

fprintf(['\nAssumes: the bias is a fixed split of brake torque (balance bar), with no\n' ...
    '         proportioning valve, no fade and equal pad friction front and rear.\n' ...
    '         The rear brakes also slow the motor rotor (no clutch, no regen).\n' ...
    '         Each axle is one unit: in a corner the lightly loaded inside rear\n' ...
    '         tire locks earlier than modelled, so cornering results are optimistic.\n' ...
    '         Provisional: tire grip scale %.2f, aero front share %.2f, CG height\n' ...
    '         %.3f m (carry-over); uncertainty ranges above are ASSUMED.\n' ...
    'Not checked: the brake test (all four wheels must lock) sets the MOST front\n' ...
    '         bias the hydraulics can still lock the rears with. That needs pedal\n' ...
    '         ratio, master cylinder and caliper sizes, which this model does not have.\n'], ...
    p.mu_derate, p.aero_df_front, p.h_cg);

out.bias_recommended   = b_rec;
out.bias_min_nominal   = b_nom;
out.bias_min_uncertain = b_unc(:)';
out.bias_required      = b_req;
out.speeds             = V_LIST;
out.lat_frac           = LAT_FRAC;
out.ax_ideal           = a_ideal;
out.ax_recommended     = a_rec;
out.loss_pct           = loss_pct;
out.tire_share_front   = tire_share;
out.t_autocross_ideal  = t_ideal;
out.t_autocross_rec    = t_rec;
out.n_balance_limited  = n_lat;
out.n_rear_brake_limited = n_rearbrake;
out.design_lat         = DESIGN_LAT;
end


function b_req = required_bias(p, V, LAT, tol)
% Smallest front torque share at which the BRAKES do not take the rear past
% its limit first, for every speed (rows) and cornering level (columns).
% More front bias only takes brake force off the rear, so "brakes take the
% rear first" is true below one bias and false above it: bisection finds it.
b_req = zeros(numel(V), numel(LAT));
for i = 1:numel(V)
    ay = ay_limit(p, V(i));
    for j = 1:numel(LAT)
        a_bal = balance_limit(p, V(i), LAT(j)*ay);
        bad = @(b) brakes_take_rear(p, V(i), LAT(j)*ay, b, a_bal);
        lo = 0;  hi = 1;
        if ~bad(lo)                             % safe even with all-rear torque
            b_req(i,j) = 0;
        else
            while hi - lo > tol
                b = (lo + hi)/2;
                if bad(b), lo = b; else, hi = b; end
            end
            b_req(i,j) = hi;
        end
    end
end
end


function a_bal = balance_limit(p, v, ay_g)
% Deceleration [g] at which the rear gives out with NO rear brake torque
% (all torque on the front). It is the weight moving forward, plus the rear
% tires slowing the rear wheels and motor rotor, that ends it there: no bias
% can do better. Inf if the front, not the rear, ends braking at full front bias.
p.brake_bias_f = 1;
[a_bal, lim] = ax_combined(p, v, ay_g, 'brake');
if ~any(strcmp(lim, {'rear', 'rear_lat'})), a_bal = Inf; end
end


function tf = brakes_take_rear(p, v, ay_g, b, a_bal)
% True if, at bias b, the rear goes first EARLIER than its balance limit:
% then it is the rear brakes that did it.
p.brake_bias_f = b;
[a, lim] = ax_combined(p, v, ay_g, 'brake');
tf = strcmp(lim, 'rear') && a < a_bal - 1e-3;
end


function y = ifelse(c, a, b)
if c, y = a; else, y = b; end
end
