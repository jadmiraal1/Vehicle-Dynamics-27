function pass = vd_selftest()
% VD_SELFTEST  Self-check: tire-artifact staleness, formula wiring, data anchors.
%   pass = vd_selftest()      run after any edit (after vd_setup)
%
% Layer 0  the tire artifact matches its inputs (hash, tire identity, mass)
% Layer 1  formulas recomputed independently match what the code returns
% Layer 2  physical invariants, data anchors and published competition scores,
%          with tolerances
% Errors on any failure. Draws no figures.

fprintf('\n================= VD SELF-TEST =================\n');

here  = fileparts(fileparts(mfilename('fullpath')));   % repo root (tests/ is below)
nfail = 0;

% No figures: hide them and switch drawing off (restored on exit or error).
fig0 = get(0, 'DefaultFigureVisible');
set(0, 'DefaultFigureVisible', 'off');
restore_fig = onCleanup(@() set(0, 'DefaultFigureVisible', fig0));

plots0 = vd_plots(false);
restore_plots = onCleanup(@() vd_plots(plots0));
t_start = tic;

% The licensed TTC data is gitignored, so CI runs without it. "Absent" means
% zero .mat files: a partial data folder still goes through the hash check.
n_ttc   = numel(dir(fullfile(here, 'TTC_Data', '*.mat')));
has_ttc = n_ttc > 0;

% ---------------------------------------------------------------- layer 0
% The tire artifact is generated; refuse it if its inputs have changed.
fprintf('\n-- artifact integrity --\n');
car = vd_car();
art = fullfile(here, ['tire_coeffs_' car '.mat']);
if ~exist(art, 'file')
    error('vd_selftest:noArtifact', ...
          '%s missing (car %s). Run: build_tire_coeffs', ['tire_coeffs_' car '.mat'], car);
end
T = load(art);
if isfield(T, 'car') && ~strcmp(T.car, car)
    error('vd_selftest:wrongCar', ...
          'Artifact belongs to car %s but vd_car() selects %s. Rebuild it.', T.car, car);
end
fprintf('%-32s %s\n', 'active car', car);

if ~has_ttc
    % Without the data the hashed file list is different, so the hash cannot
    % be compared. Report a SKIP rather than a false pass or fail.
    fprintf('%-32s %s\n', 'tire artifact fresh (hash)', 'SKIP - no TTC_Data');
    fprintf(2, ['  ! TTC_Data/ is absent, so the staleness gate is NOT covered by ' ...
                'this run.\n    Nothing here can tell you the artifact matches the ' ...
                'fit code. Run the\n    full suite locally (data present) before ' ...
                'trusting a tire change.\n']);
end
want = vd_hash(tire_src_files());
if ~isfield(T, 'src_hash'), stored = '(none)'; else, stored = T.src_hash; end
if has_ttc && ~strcmp(stored, want)
    fprintf(2, ['\n*** Stale tire artifact ***\n' ...
        'The tire artifact was built from different inputs than are on disk.\n' ...
        '  stored: %s\n  actual: %s\n' ...
        'The tire fit code, the TTC data or the car mass changed since the last\n' ...
        'build, so the car is running on grip that no longer matches.\n\n' ...
        'Run:  build_tire_coeffs\n' ...
        'Then vd_golden, to see which results moved before you share any of them.\n\n'], stored, want);
    error('vd_selftest:staleArtifact', 'tire_coeffs_%s.mat is stale.', car);
end
if has_ttc
    fprintf('%-32s %s\n', 'tire artifact fresh (hash)', 'PASS');
end

% The hash covers the fit code and the TTC data, not the car config. Check
% the two config facts the artifact depends on directly: tire identity here,
% the design load below.
cfg_now = feval(['config_' car]);
for fld = {'tire_id', 'tire_data_prefix'}
    if ~isfield(T, fld{1})
        error('vd_selftest:noTireId', ...
            'The tire artifact does not record %s. Run:  build_tire_coeffs', fld{1});
    end
    if ~strcmp(T.(fld{1}), cfg_now.(fld{1}))
        error('vd_selftest:wrongTire', ...
            ['The artifact was built for %s = "%s" but cars/config_%s.m now ' ...
             'says "%s".\nThe grip in p describes a different tire.\n' ...
             'Run:  build_tire_coeffs'], fld{1}, T.(fld{1}), car, cfg_now.(fld{1}));
    end
end
fprintf('%-32s %s\n', 'tire identity matches config', 'PASS');

p0 = vehicle_params();
if ~isfield(T, 'Fz_design_lbf')
    fprintf(2, 'The tire artifact predates the Fz_design check. Run build_tire_coeffs.\n');
    error('vd_selftest:noFzDesign', 'artifact has no Fz_design_lbf.');
end
dFz = abs(p0.Fz_design_lbf - T.Fz_design_lbf);
if dFz > 1e-6 * max(1, T.Fz_design_lbf)
    fprintf(2, ['\n*** Design load moved ***\n' ...
        'The car mass changed since the tire artifact was built.\n' ...
        '  artifact built at : %.2f lbf/corner\n' ...
        '  params now give   : %.2f lbf/corner  (m = %.2f kg)\n' ...
        'Tire mu is read at the design load and falls with load, so the stored\n' ...
        'grip no longer describes this car.\n\n' ...
        'Run:  build_tire_coeffs, then vd_selftest and vd_golden again.\n\n'], ...
        T.Fz_design_lbf, p0.Fz_design_lbf, p0.m);
    error('vd_selftest:designLoadMoved', 'design corner load != artifact.');
end
fprintf('%-32s PASS  (%.1f lbf/corner)\n', 'design load matches artifact', T.Fz_design_lbf);

% Grip must come from the artifact, never be typed into vehicle_params.m.
src  = fileread(fullfile(here, 'vehicle_params.m'));
body = regexprep(src, '%[^\n]*', '');            % strip comments first
bad  = {};
for k = {'mu_y_raw', 'mu_anisotropy', 'mu_x_raw'}
    if ~isempty(regexp(body, ['p\.' k{1} '\s*=\s*[\d\.]'], 'once'))
        bad{end+1} = k{1}; %#ok<AGROW>
    end
end
ok = isempty(bad);
nfail = nfail + ~ok;
if ok
    fprintf('%-32s PASS\n', 'grip not hand-typed in params');
else
    fprintf('%-32s FAIL  <-- literal: %s\n', 'grip not hand-typed in params', ...
            strjoin(bad, ', '));
end
fprintf('%-32s INFO  (%s)\n', 'grip basis', T.basis);

% ---------------------------------------------------------------- layer 1
p = vehicle_params();

% The measured friction-ellipse exponents must reach p; otherwise lap_sim
% quietly falls back to n = 2 (a circle).
for fld = {'n_env_drive','n_env_brake'}
    if ~isfield(p, fld{1}) || ~isfinite(p.(fld{1}))
        error('vd_selftest:ellipseExpUnwired', ...
            ['p.%s is missing/NaN - vehicle_params did not load it, so lap_sim ' ...
             'silently uses the n=2 circle. Re-run build_tire_coeffs and check the ' ...
             'vehicle_params LOADED block.'], fld{1});
    end
end

evalc('out  = run_load_transfer_targets();');
if has_ttc
    evalc('R = ttc_fit();');       % reads TTC_Data directly - the one fit that does
else
    R = [];
end
evalc('out2 = run_gg_targets();');
evalc('H    = run_handling_targets();');
gg0 = gg_envelope(p, 0);
G12 = axle_grip(p, 12);
g12  = gg_envelope(p, 12);
p_pm = p;  p_pm.grip_model = 'pointmass';   % same car, point-mass lateral limit
p_lm = p;  p_lm.long_model = 'pointmass';   % same car, point-mass longitudinal edges

% --- camber: zero camber must reproduce the no-camber model exactly -------
cam0  = struct('fo', 0, 'fi', 0, 'ro', 0, 'ri', 0);
cam2  = struct('fo', 2, 'fi', -2, 'ro', 2, 'ri', -2);
p_c0  = vd_set(p, 'camber_deg', cam0);
p_c2  = vd_set(p, 'camber_deg', cam2);
G12c0 = axle_grip(p_c0, 12);
G12c2 = axle_grip(p_c2, 12);
Fz_t  = 200;                                  % a load inside the fitted box
TF0   = tire_forces(p, Fz_t, [], 0);
a_swp = 0:0.1:25;
TFc   = tire_forces(p, Fz_t, a_swp, 0);
RL20  = road_loads(p, 20);

% --- lap solver: curvature sign must not matter; two 75 m integrators agree
s_t = (0:1:120)';  k_t = zeros(size(s_t));  k_t(40:80) = 1/15;
[~, t_left]  = lap_sim(p, s_t,  k_t, 0, false);
[~, t_right] = lap_sim(p, s_t, -k_t, 0, false);
s75 = (0:0.1:fsae_rules().accel_m)';
[~, t75_lap] = lap_sim(p, s75, zeros(size(s75)), 0, false);
[t75_acc, v75_acc, tr75] = accel_time(p);

% --- trace comparator: made-up traces with known differences ------------
x_tc   = (0:0.1:10)';
B_tc   = struct('syn', struct('x', x_tc, 'y', sin(x_tc), 'z', 100*x_tc));
G_bump = B_tc;  G_bump.syn.y(37) = G_bump.syn.y(37) + 1e-4;
G_tiny = B_tc;  G_tiny.syn.y(37) = G_tiny.syn.y(37) + 1e-8;
G_size = B_tc;  G_size.syn = structfun(@(c) c(1:end-1), B_tc.syn, 'UniformOutput', false);
G_nan  = B_tc;  G_nan.syn.z(5) = NaN;
G_gone = B_tc;  G_gone.syn = rmfield(B_tc.syn, 'z');
G_add  = B_tc;  G_add.syn.w = x_tc;
G_zb   = B_tc;  G_zb.syn.z(37) = G_zb.syn.z(37) + 1e-4;
B_nn   = B_tc;  B_nn.syn.z(5) = NaN;  B_nn.syn.y(6) = Inf;
G_tr   = struct('other', B_tc.syn);
[~, R_zb] = trace_compare(B_tc, G_zb, 1e-6);
Rz = R_zb(strcmp({R_zb.channel}, 'z'));
ok_nn  = trace_compare(B_nn, B_nn, 1e-6);
[ok_tr, R_tr] = trace_compare(B_tc, G_tr, 1e-6);
i_tr   = [find(strcmp({R_tr.trace}, 'syn') & strcmp({R_tr.status}, 'gone')), find(strcmp({R_tr.trace}, 'other') & strcmp({R_tr.status}, 'added'))];
i_a5   = arrayfun(@(vv) find(tr75.v >= vv, 1), [5 10 15 20]);
a_tr   = (tr75.v(i_a5 + 1) - tr75.v(i_a5)) ./ (tr75.t(i_a5 + 1) - tr75.t(i_a5));
a_ref  = arrayfun(@(i) ax_limit(p, tr75.v(i), 'accel') * p.g, i_a5);
ok_same = trace_compare(B_tc, B_tc, 1e-6);
[ok_bump, R_bump] = trace_compare(B_tc, G_bump, 1e-6);
ok_tiny = trace_compare(B_tc, G_tiny, 1e-6);
[ok_size, R_size] = trace_compare(B_tc, G_size, 1e-6);
ok_nan  = trace_compare(B_tc, G_nan, 1e-6);
ok_gone = trace_compare(B_tc, G_gone, 1e-6);
[ok_add, R_add] = trace_compare(B_tc, G_add, 1e-6);
Rb_y = R_bump(strcmp({R_bump.channel}, 'y'));

% --- tire slip drag: zero on a straight; Fy^2/C_alpha in the linear range ---
% Hand calculation at 0.1 g, 15 m/s: each axle's slip angle is its yaw-balance
% share divided by the axle cornering stiffness (both tires at one slip angle).
RL15  = road_loads(p, 15);   A01 = 0.1*p.g;
dFf01 = p.LLTD*p.m*A01*p.h_cg/p.t_f;   dFr01 = (1-p.LLTD)*p.m*A01*p.h_cg/p.t_r;
Fz01  = [RL15.Nf/2+dFf01; RL15.Nf/2-dFf01; RL15.Nr/2+dFr01; RL15.Nr/2-dFr01] / p.N_PER_LBF;
Ca01  = tire_forces(p, Fz01, [], [0;0;0;0]).Ca_lbf_deg * p.N_PER_LBF;   % [N/deg]
Fyf01 = p.m*A01*p.b/p.L;   Fyr01 = p.m*A01*p.a/p.L;
sd_hand = Fyf01*sind(Fyf01/(Ca01(1)+Ca01(2))) + Fyr01*sind(Fyr01/(Ca01(3)+Ca01(4)));
p_sd0 = vd_set(p, 'slip_drag', 'on', 'camber_deg', cam0);
% Skidpad speed the car can HOLD: with slip drag off, nothing extra to push
% against, so it equals the grip limit; with it on, it must be lower.
k_sk   = 1/fsae_rules().skidpad_R_m;
p_sdx  = vd_set(p, 'slip_drag', 'off');
v_sk   = corner_speed(p, k_sk);
v_hold = corner_speed(p, k_sk, [], 'hold');

% --- brakes: fixed brake-torque split (brake_split) ---------------------
pBf = p;  pBf.brake_model = 'fixed';  pBf.brake_bias_f = 0.70;
pBi = p;  pBi.brake_model = 'ideal';
% With no spinning parts and no driveline drag, torque split = tire-force split.
q0 = vd_set(pBf, 'I_wheel', 0, 'I_rotor', 0, 'b_driveline', 0, 'Tc_driveline', 0);
R0 = road_loads(q0, 12);   [~, ~, Fx0] = brake_split(q0,  R0, 10, inf, inf, R0.F_ext);
RB = road_loads(pBf, 12);  [~, ~, FxB] = brake_split(pBf, RB, 10, inf, inf, RB.F_ext);
% The best fixed bias reaches the ideal limit; no bias beats it.
b_grid = 0.55:0.005:0.85;
a_grid = arrayfun(@(b) ax_limit(setfield(pBf, 'brake_bias_f', b), 12, 'brake'), b_grid); %#ok<SFLD>
a_id12 = ax_limit(pBi, 12, 'brake');
[~, lim_rear]  = ax_combined(setfield(pBf, 'brake_bias_f', 0.30), 12, 0, 'brake'); %#ok<SFLD>
[~, lim_front] = ax_combined(setfield(pBf, 'brake_bias_f', 0.95), 12, 0, 'brake'); %#ok<SFLD>

% --- scoring: a car faster than the whole field must take the maximum ------
Fc = fsae_field(p.competition);

LT12  = load_transfer(p, 1.2, -0.5);
K05   = understeer_at(p, -0.5);
Wf05  = p.m*p.g*p.b/p.L + p.m*0.5*p.g*p.h_cg/p.L;   Wr05 = p.m*p.g - Wf05;
Caf05 = 2*polyval(p.Ca_coef, Wf05/2/p.N_PER_LBF)*p.lambda_Ca*p.N_PER_LBF*180/pi;
Car05 = 2*polyval(p.Ca_coef, Wr05/2/p.N_PER_LBF)*p.lambda_Ca*p.N_PER_LBF*180/pi;
[v_e, t_e, E_e] = lap_sim(p_sdx, s_t, k_t, 0, false);
vm_e  = 0.5*(v_e(1:end-1) + v_e(2:end));   ds_e = diff(s_t);
Fr_e  = 0.5*p.rho*p.CdA*vm_e.^2 + p.Crr*(p.m*p.g + 0.5*p.rho*p.ClA*vm_e.^2) ...
        + (p.b_driveline*vm_e/p.Re + p.Tc_driveline)/p.Re;
D_e   = lap_duty_cycle(p_sdx, v_e, s_t, k_t);
I200  = 200 + 50/0.47;
v20   = corner_speed(p, 1/20);
Wfs   = p.m*p.g*p.b/p.L;   Wrs = p.m*p.g*p.a/p.L;
Cafs  = 2*polyval(p.Ca_coef, Wfs/2/p.N_PER_LBF)*p.lambda_Ca*p.N_PER_LBF*180/pi;
Cars  = 2*polyval(p.Ca_coef, Wrs/2/p.N_PER_LBF)*p.lambda_Ca*p.N_PER_LBF*180/pi;
K_bm  = Wfs/Cafs - Wrs/Cars;
B_bm  = bicycle_model(p, Cafs, Cars, 10);
if K_bm < 0
    vc_got = B_bm.v_crit;   vc_want = sqrt(p.g*p.L/(-K_bm));
else
    vc_got = double(isinf(B_bm.v_crit));   vc_want = 1;
end
Ca_has_vertex = numel(p.Ca_coef) == 3 && p.Ca_coef(1) < 0;
Ca_vertex = -p.Ca_coef(2)/(2*p.Ca_coef(1));
below_vertex = ~Ca_has_vertex || all([[Wf05 Wr05 Wfs Wrs]/2/p.N_PER_LBF, Fz_t] < Ca_vertex);

C = {
  'mu_y = raw * derate',       p.mu_y,            p.mu_y_raw * p.mu_derate
  'mu_x = raw * derate',       p.mu_x,            p.mu_x_raw * p.mu_derate
  'mu_x_raw = mu_y_raw * ani', p.mu_x_raw,        p.mu_y_raw * p.mu_anisotropy
  'params grip == artifact',   p.mu_y_raw,        T.mu_y_raw
  'CG ceiling = t/2/(SF mu)',  out.h_cg_ceiling,  (out.cfg.t_mean/2)/(out.cfg.SF_rollover*out.cfg.mu)
  'Track floor = 2 h SF mu',   out.track_floor,   2*p.h_cg*out.cfg.SF_rollover*out.cfg.mu
  'Brake bias = Xf + mu h/L',  out.bias_f,        p.mass_dist_f + out.cfg.D_design*p.h_cg/p.L
  'Mass sens = mu g h / t',    out.dWlat_per_kg,  out.cfg.mu*p.g*p.h_cg/out.cfg.t_mean
  'gg ay(v=0) = mu_y',         gg0.ay,            p.mu_y
  'gg brake(0) = mu_x + Crr',  gg0.ax_brake,      p.mu_x + p.Crr     % tires + rolling resistance stop m
  'skidpad ay = v^2/(R g)',    out2.ay_skid,      out2.v_skid^2/(out2.cfg.R_skid*p.g)
  'v_max = rev-limit formula', p.v_max,           (p.rpm_motor_max/p.gear_ratio)*(2*pi/60)*p.Re
  'corner_speed(0) = v_max',   corner_speed(p,0), p.v_max
  'K = Wf/Caf - Wr/Car',       H.K_deg_per_g,     (p.Wf_static/H.Ca_axle_f - p.Wr_static/H.Ca_axle_r)*180/pi
  'Ca_axle from ARTIFACT',     H.Ca_coef_source,  1
  'axle Fy demand = b/L',      G12.dem_f/(p.m*G12.ay_lim_g*p.g), p.b/p.L
  'grip_model default axle',   double(strcmp(p.grip_model,'axle')),  1
  'ay_limit axle = axle_grip', ay_limit(p, 12),    G12.ay_lim_g
  'ay_limit pmass = gg.ay',    ay_limit(p_pm, 12), g12.ay
  'n_env_drive loaded (p=art)',p.n_env_drive,      T.n_env_drive
  'n_env_brake loaded (p=art)',p.n_env_brake,      T.n_env_brake
  'long_model default combined', double(strcmp(p.long_model,'combined')), 1
  'ax_limit pmass = gg accel', ax_limit(p_lm, 12, 'accel'), g12.ax_accel
  'ax_limit pmass = gg brake', ax_limit(p_lm, 12, 'brake'), g12.ax_brake
  'brake_model default fixed', double(strcmp(p.brake_model,'fixed') || ~isfinite(p.brake_bias_f)), 1
  'brake: no inertia, torque=Fx', Fx0(1)/sum(Fx0),          0.70
  'brake: tire Fx = m*D - F_ext', sum(FxB),                 p.m*10 - RB.F_ext
  'brake: rotor shifts Fx front', double(FxB(1)/sum(FxB) > 0.70), 1
  % --- camber reduction: gamma = 0 must reproduce the pre-camber model ---
  'mu_of_load 2arg == 3arg@0', mu_of_load(p, Fz_t),          mu_of_load(p, Fz_t, 0)
  'axle_grip camber0 == base', G12c0.ay_lim_g,               G12.ay_lim_g
  'tire_camber fD(0) == 1',    tire_camber(p, Fz_t, 0),      1
  'tire_camber fC(0) == 1',    second_out(@() tire_camber(p, Fz_t, 0)), 1
  'tire_forces mu == mu_of_load', TF0.mu_y,                  mu_of_load(p, Fz_t)
  'tire_forces Ca == artifact',TF0.Ca_lbf_deg,               polyval(p.Ca_coef, Fz_t)*p.lambda_Ca
  'tire_forces curve peak = D',max(TFc.Fy_lbf),              TF0.Fy_max_lbf
  'schema version == 2',       p.tire_schema_version,        2
  'axle loads sum to N',       RL20.Nf + RL20.Nr,            RL20.N
  'rear load: weight + CoP',   RL20.Nr,                      (1-p.mass_dist_f)*p.m*p.g + (1-p.aero_df_front)*RL20.DF
  'lap_sim: left == right',    t_left,                       t_right
  'beat the field: accel = 100', fsae_points(struct('accel', 0.9*min(Fc.accel.t)), Fc), 100
  'slip drag = 0 on a straight', slip_drag(p, 15, 0),          0
  'slip drag off -> 0',        slip_drag(vd_set(p, 'slip_drag', 'off'), 15, 1.0), 0
  'slip drag array == points', max(abs(slip_drag(p, [10 15 20], [0.5 1.0 1.4]) - ...
                               [slip_drag(p, 10, 0.5) slip_drag(p, 15, 1.0) slip_drag(p, 20, 1.4)])), 0
  'skidpad hold = limit, drag off', corner_speed(p_sdx, k_sk, [], 'hold'), corner_speed(p_sdx, k_sk)
  'road_loads DF',             RL20.DF,                      0.5*p.rho*p.ClA*20^2
  'road_loads F_drag',         RL20.F_drag,                  0.5*p.rho*p.CdA*20^2
  'road_loads F_dl',           RL20.F_dl,                    (p.b_driveline*20/p.Re + p.Tc_driveline)/p.Re
  'mu_of_load @100 lbf',       mu_of_load(p, 100),           polyval(p.mu_coef, 100)*p.mu_derate
  'LT lat front @1.2 g',       LT12.dW_lat_f,                p.LLTD*p.m*1.2*p.g*p.h_cg/p.t_f
  'LT lat rear @1.2 g',        LT12.dW_lat_r,                (1-p.LLTD)*p.m*1.2*p.g*p.h_cg/p.t_r
  'understeer_at -0.5 g',      K05,                          (Wf05/Caf05 - Wr05/Car05)*180/pi
  'motor_eff loss lock 3000/100', second_out(@() motor_eff(3000, 100)), 1585.2556
  'motor_eff loss lock 3000/200', second_out(@() motor_eff(3000, 200)), ...
                               1.011e-4*3000^2 + 0.0164*I200^2 + 1.680e-9*(3000*I200)^2 + 115
  'bicycle_model v_crit',      vc_got,                       vc_want
  'lap energy balance',        (E_e.drive_wheel_Wh - E_e.brake_wheel_Wh)*3600, ...
                               0.5*p.k_rot*p.m*(v_e(end)^2 - v_e(1)^2) + sum(Fr_e.*ds_e)
  'consistency: duty P_wheel*dt = drive', sum(D_e.P_wheel_W.*D_e.dt), E_e.drive_wheel_Wh*3600
  'consistency: duty sum(dt) = lap time', sum(D_e.dt),       t_e
  'accel trace ends at accel_time t', tr75.t(end),           t75_acc
  'accel trace ends at v_end',  tr75.v(end),                 v75_acc
  'accel trace: x = trapz(t, v)', tr75.x(end),               trapz(tr75.t, tr75.v)
  'trace_compare bump err = 1e-4/peak', Rb_y.err,            1e-4/max(abs(sin(x_tc)))
  'trace_compare bump at row 37', Rb_y.idx,                  37
  'trace_compare bump at x(37)', Rb_y.at,                    x_tc(37)
  'trace_compare z bump = 1e-4/peak', Rz.err,                1e-4/max(abs(100*x_tc))
};

fprintf('\n-- formula wiring --\n');
fprintf('%-37s %12s %12s   %s\n','check','script','recompute','result');
for i = 1:size(C,1)
    got = C{i,2};  wantv = C{i,3};
    ok  = abs(got-wantv) <= 1e-6*max(1,abs(wantv));
    nfail = nfail + ~ok;
    fprintf('%-37s %12.5f %12.5f   %s\n', C{i,1}, got, wantv, tern(ok,'PASS','FAIL'));
end

% ---------------------------------------------------------------- layer 2
fprintf('\n-- data anchors --\n');
% (1) raw-data anchors (need TTC data), (2) physical invariants with tolerances.
inr = @(x,lo,hi) double(x >= lo & x <= hi);
% fsae_points against every published score of the competition in p. The
% published scores are rounded and come from unrounded times, so allow 0.1.
res = score_residuals(Fc);
A = {};
if has_ttc
    % (1) raw-data anchor - fit-method-independent. Needs the licensed data.
    A = [A; {'ttc_fit LC0 pctile (data)', R.LC0_16x75.mu_y_raw, 2.602, 0.030}];
end
A = [A; {
  % (2) physical invariants
  % wide band: catches a units slip, does not pin the value
  'mu_y_raw in [2.0,2.7]',     inr(p.mu_y_raw, 2.0, 2.7),        1, 0.5
  'anisotropy in [0.90,1.10]', inr(p.mu_anisotropy, 0.90, 1.10), 1, 0.5
  'axle ay in (0.85,1.0)*mu_y',inr(G12.ay_lim_g, 0.85*p.mu_y, p.mu_y), 1, 0.5
  'axle limit < point mass',   double(ay_limit(p,12) < ay_limit(p_pm,12)), 1, 0.5
  'ellipse exp drive not n=2', inr(p.n_env_drive, 1.5, 1.98), 1, 0.5
  'ellipse exp brake not n=2', inr(p.n_env_brake, 1.5, 1.98), 1, 0.5
  'ax accel axle < point mass',double(ax_limit(p,3,'accel') < ax_limit(p_lm,3,'accel')), 1, 0.5
  'ax brake axle < point mass',double(ax_limit(p,12,'brake') < ax_limit(p_lm,12,'brake')), 1, 0.5
  'combined(ay=0) = axle accel',ax_combined(p,12,0,'accel'), ax_limit(p,12,'accel'), 2e-3
  'combined(ay=0) = axle brake',ax_combined(p,12,0,'brake'), ax_limit(p,12,'brake'), 2e-3
  'combined = axle brake, ideal',ax_combined(pBi,12,0,'brake'), ax_limit(pBi,12,'brake'), 2e-3
  'fixed bias never beats ideal',double(max(a_grid) <= a_id12*(1+1e-6)), 1, 0.5
  'best fixed bias ~= ideal',  max(a_grid)/a_id12,      1, 0.01
  'bias 0.30: rear goes first',double(strcmp(lim_rear, 'rear')),   1, 0.5
  'bias 0.95: front goes first',double(strcmp(lim_front, 'front')), 1, 0.5
  'combined falls with ay',    double(ax_combined(p,12,0.8*G12.ay_lim_g,'accel') < ax_combined(p,12,0,'accel')), 1, 0.5
  'motor map 96% island',      inr(motor_eff(2500,110), 0.945, 0.965), 1, 0.5
  'motor map high-torque band',inr(motor_eff(2500,220), 0.925, 0.945), 1, 0.5
  'accel_time ~ lap_sim 75 m', t75_acc,                  t75_lap, 0.01
  'accel trace starts at rest', double(tr75.t(1) == 0 && tr75.x(1) == 0 && tr75.v(1) == 0), 1, 0.5
  'accel trace reaches 75 m at end', double(tr75.x(end) >= fsae_rules().accel_m && tr75.x(end-1) < fsae_rules().accel_m), 1, 0.5
  'trace_compare: identical passes', double(ok_same), 1, 0.5
  'trace_compare: 1e-4 bump moves', double(~ok_bump && strcmp(Rb_y.status, 'moved')), 1, 0.5
  'trace_compare: 1e-8 bump passes', double(ok_tiny), 1, 0.5
  'trace_compare: shorter -> resized', double(~ok_size && all(strcmp({R_size.status}, 'resized'))), 1, 0.5
  'trace_compare: new NaN fails', double(~ok_nan), 1, 0.5
  'trace_compare: lost channel fails', double(~ok_gone), 1, 0.5
  'trace_compare: new channel passes', double(ok_add && any(strcmp({R_add.status}, 'added'))), 1, 0.5
  'trace_compare: NaN/Inf == same',  double(ok_nn), 1, 0.5
  'trace_compare: renamed trace fails', double(~ok_tr && numel(i_tr) == 2), 1, 0.5
  'accel trace a = ax_limit*g (5-20)', max(abs(a_tr(:) ./ a_ref(:) - 1)), 0, 0.01
  'hand-Ca test loads < Ca vertex', double(below_vertex), 1, 0.5
  'corner_speed R20: v^2k=ay*g', v20^2*(1/20) / (ay_limit(p, v20)*p.g), 1, 1e-6
  % wiring / regression locks (tautological against the artifact, tight)
  'mu_of_load @edge cont.',    mu_of_load(p, p.Fz_fit_max), polyval(p.mu_coef, p.Fz_fit_max)*p.mu_derate, 1e-9
  'mu_of_load outer=artifact', mu_of_load(p, T.Fz_outer_limit_lbf), T.mu_outer_central, 1e-6
  'hi-load band non-negative', double(T.mu_outer_central >= T.mu_outer_low - 1e-9), 1, 0.5
  % --- camber: is it fitted, wired, and pointing the right way? ---------
  'camber fit succeeded',      double(strcmp(p.camber_status, 'ok')), 1, 0.5
  'camber levels reached >=2deg', double(p.camber_gamma_max_deg >= 2), 1, 0.5
  'mf_bin table promoted',     double(numel(p.mf_bin_Fz_lbf) >= 3), 1, 0.5
  'camber COSTS peak @ high Fz', double(tire_camber(p, p.camber_Fz_max_lbf, 4) < 1), 1, 0.5
  'camber peak worse as Fz up', double(tire_camber(p, p.camber_Fz_max_lbf, 4) < tire_camber(p, p.camber_Fz_min_lbf, 4)), 1, 0.5
  'camber cuts stiffness',     double(second_out(@() tire_camber(p, Fz_t, 4)) < 1), 1, 0.5
  'camber thrust +ve, grows',  double(third_out(@() tire_camber(p, p.camber_Fz_max_lbf, 4)) > third_out(@() tire_camber(p, p.camber_Fz_min_lbf, 4))), 1, 0.5
  'camber clamped past box',   tire_camber(p, Fz_t, 3*p.camber_gamma_max_deg), tire_camber(p, Fz_t, p.camber_gamma_max_deg), 1e-12
  'axle_grip RESPONDS to camber', double(abs(G12c2.ay_lim_g - G12.ay_lim_g) > 1e-4), 1, 0.5
  'camber fit RMS < 8%',       double(max(T.camber_rms(1:2)) < 0.08), 1, 0.5
  % --- tire slip drag (linear range: hand calc to 1 %, scales as ay^2) ---
  'slip drag = Fy^2/Ca @0.1 g',slip_drag(p_sd0, 15, 0.1) / sd_hand, 1, 0.01
  'slip drag ~ ay^2 (lin.)',   slip_drag(p_sd0, 15, 0.2) / slip_drag(p_sd0, 15, 0.1), 4, 0.1
  'skidpad hold below limit',  double(v_hold < v_sk), 1, 0.5
  % --- scoring reproduces the published results (largest error, points) --
  'accel pts = published',     res.accel,          0, 0.10
  'skidpad pts = published',   res.skidpad,        0, 0.10
  'autocross pts = published', res.autocross,      0, 0.10
  'endurance time = published',res.endurance_time, 0, 0.10
  'endurance laps = published',res.endurance_laps, 0, 1e-9
  'efficiency pts = published',res.efficiency,     0, 0.10
}];
for i = 1:size(A,1)
    got = A{i,2}; wantv = A{i,3}; tol = A{i,4};
    ok = abs(got-wantv) <= tol;
    nfail = nfail + ~ok;
    fprintf('%-37s %12.5f %12s   %s\n', A{i,1}, got, ...
            sprintf('%.3f+/-%.3f', wantv, tol), tern(ok,'PASS','FAIL'));
end

close all;

pass    = (nfail == 0);
nchecks = size(C,1) + size(A,1) + 2;
fprintf('-----------------------------------------------\n');
fprintf('%s   (%d checks, %d failed) in %.1f s%s\n', ...
        tern(pass,'ALL PASS','*** FAILURES ***'), nchecks, nfail, toc(t_start), ...
        tern(has_ttc, '', '   [CI mode: no TTC_Data - fit and staleness NOT covered]'));
if ~pass
    error('vd_selftest:failed','%d self-test check(s) failed - see table above.', nfail);
end
end

function r = score_residuals(F)
% Largest |fsae_points - published score| over every team, per event.
R = fsae_rules();
for e = {'accel', 'skidpad', 'autocross'}
    k = e{1};  X = F.(k);  d = zeros(numel(X.t), 1);
    for i = 1:numel(X.t)
        [~, b] = fsae_points(struct(k, X.t(i)), F);
        d(i) = b.(k) - X.score(i);
    end
    r.(k) = max(abs(d));
end
X = F.endurance;
r.endurance_laps = max(abs(reshape(R.endurance_lap_points(X.laps + 1), [], 1) - X.laps_score(:)));
d = [];
for i = find(~isnan(X.t))'
    [~, b] = fsae_points(struct('endurance_lap', X.t(i)/X.laps(i), 'laps', X.laps(i)), F);
    pub = X.time_score(i);  if isnan(pub), pub = 0; end    % blank: no time points
    d(end+1) = b.endurance_time - pub; %#ok<AGROW>
end
r.endurance_time = max(abs(d));
X = F.efficiency;
d = [];
for i = find(~isnan(X.co2_lap))'
    ev = struct('endurance_lap', X.lap_s(i), 'laps', X.laps(i), ...
                'energy_lap_kWh', X.co2_lap(i) / R.co2_kg_per_kWh);
    [~, b] = fsae_points(ev, F);
    pub = X.score(i);  if isnan(pub), pub = 0; end         % blank: not eligible
    d(end+1) = b.efficiency - pub; %#ok<AGROW>
end
r.efficiency = max(abs(d));
end

function v = second_out(f)
% Second output of f(), for use inside the table literals above.
[~, v] = f();
end

function v = third_out(f)
[~, ~, v] = f();
end

function s = tern(c,a,b)
if c, s = a; else, s = b; end
end
