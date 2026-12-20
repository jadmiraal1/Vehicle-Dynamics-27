function varargout = vd_traces(mode, tol, refdir)
% VD_TRACES  Full model and lap traces, compared point by point with a baseline.
%
%   vd_traces()                   compare with the baseline; error if a trace moved
%   vd_traces('bless')            rewrite the baseline (a deliberate act, as vd_golden)
%   vd_traces('show')             list every trace and channel, compare nothing
%   vd_traces(mode, tol)          tolerance as a fraction of each channel's peak
%                                 (default 1e-6)
%   vd_traces(mode, tol, refdir)  baseline folder (default tests/refs/traces_<CAR>)
%   [pass, R] = vd_traces(...)    check mode returns instead of erroring: pass,
%                                 and one row per channel (see trace_compare)
%   S = vd_traces('show')         the traces themselves
%
% vd_golden keeps a vector longer than 12 values only as n/min/max/mean, so a
% lap whose speed trace changes shape but keeps its peak and mean passes it.
% This keeps every point of:
%   <track>_nodes      lap_sim speed at every node (autocross from rest;
%                      representative and endurance flying laps)
%   <track>_segments   every lap_duty_cycle channel per segment
%   endurance_cap_*    the endurance lap at the power cap fsae_events finds
%   accel_75m          the 75 m run (accel_time)
%   limits_vs_speed    ay_limit, ax_limit and the point-mass edges
%   gg_at_speed        ax_combined against lateral usage at three speeds
%   corner_vs_radius   corner_speed, grip limit and 'hold'
%   tire_vs_load       tire_forces, mu_of_load (both high-load modes), camber
%   tire_curves        Fy against slip angle at five loads
%   understeer_vs_ax   understeer_at
%   yaw_vs_speed       bicycle_model at the static-load stiffnesses
% Each trace is one CSV, one column per channel, the first column its axis,
% so a pull-request diff shows which rows moved.
%
% Workflow, as vd_golden: vd_traces, read every moved channel, then
% vd_traces('bless') and commit tests/refs/traces_<CAR>/ with the code.
% To compare with another commit without a committed baseline, bless that
% commit into a scratch folder d with vd_traces('bless', [], d), then run
% vd_traces('check', [], d) on the branch.
%
% Not covered: anything that needs TTC_Data (the tire fits).

if nargin < 1 || isempty(mode), mode = 'check'; end
if nargin < 2 || isempty(tol),  tol  = 1e-6;    end
mode = lower(mode);
assert(ismember(mode, {'check', 'bless', 'show'}), 'vd_traces:badMode', ...
    'mode must be ''check'', ''bless'' or ''show'' (got ''%s'').', mode);

here = fileparts(fileparts(mfilename('fullpath')));
car  = vd_car();
if nargin < 3 || isempty(refdir)
    refdir = fullfile(here, 'tests', 'refs', ['traces_' car]);
end

fig0 = get(0, 'DefaultFigureVisible');
set(0, 'DefaultFigureVisible', 'off');
restore_fig = onCleanup(@() set(0, 'DefaultFigureVisible', fig0));
plots0 = vd_plots(false);
restore_plots = onCleanup(@() vd_plots(plots0));

fprintf('\n================= VD TRACES =================\n');
fprintf('car %s   mode %s   tol %.0e of channel peak\n', car, mode, tol);

t0 = tic;
S = [];
evalc('S = collect(vehicle_params());');
close all;
names = fieldnames(S);
npts  = sum(cellfun(@(n) numel(fieldnames(S.(n))) * numel(first(S.(n))), names));
fprintf('collected %d traces, %d values in %.1f s\n', numel(names), npts, toc(t0));

switch mode
    case 'show'
        fprintf('\n%-28s %7s   %s\n', 'trace', 'points', 'channels');
        for i = 1:numel(names)
            c = fieldnames(S.(names{i}));
            fprintf('%-28s %7d   %s\n', names{i}, numel(S.(names{i}).(c{1})), strjoin(c', ' '));
        end
        if nargout, varargout{1} = S; end
        return

    case 'bless'
        write_set(refdir, S, car);
        fprintf('\nBLESSED %d traces into %s\n', numel(names), shortpath(refdir, here));
        fprintf('Commit it in the SAME commit as the code change that moved it.\n');
        if nargout, varargout{1} = S; end
        return
end

% ---- check ---------------------------------------------------------------
if ~exist(refdir, 'dir') || isempty(dir(fullfile(refdir, '*.csv')))
    error('vd_traces:noBaseline', ...
        ['No trace baseline in %s.\nGenerate it on a machine with the ' ...
         'Optimization Toolbox with:\n\n    vd_traces(''bless'')\n\n' ...
         'then commit the folder.'], shortpath(refdir, here));
end

B = read_set(refdir);
[pass, R] = trace_compare(B, S, tol);
report(R, B, S);

if nargout
    varargout{1} = pass;
    if nargout > 1, varargout{2} = R; end
elseif ~pass
    error('vd_traces:drift', ...
        ['Traces moved. If every channel above is a change you MEANT to make,\n' ...
         'run vd_traces(''bless'') and commit %s with your code.'], shortpath(refdir, here));
end
if pass, fprintf('ALL TRACES MATCH\n'); end
end

% =========================================================================
function S = collect(p)
here = vd_root();
R = fsae_rules();
S = struct();

% --- laps -----------------------------------------------------------------
for tk = {'autocross', 'representative', 'endurance'}
    [s, k, ~, ~, prov] = load_track(fullfile(here, 'tracks', ['track_' tk{1} '.csv']));
    S = add_lap(S, tk{1}, p, s, k, prov.closed);
end
ev = fsae_events(p, {'endurance'});
if isfinite(ev.cap_W)
    q = p;  q.P_max = min(p.P_max, ev.cap_W);
    S = add_lap(S, 'endurance_cap', q, s, k, true);
end

[~, ~, tr] = accel_time(p, R.accel_m);
S.accel_75m = struct('t_s', tr.t, 'x_m', tr.x, 'v_mps', tr.v);

% --- limits the lap sim is built from ------------------------------------
v  = linspace(1, p.v_max, 60)';
gg = gg_envelope(p, v);
S.limits_vs_speed = struct( ...
    'v_mps',        v, ...
    'ay_g',         arrayfun(@(x) ay_limit(p, x), v), ...
    'ax_accel_g',   arrayfun(@(x) ax_limit(p, x, 'accel'), v), ...
    'ax_brake_g',   arrayfun(@(x) ax_limit(p, x, 'brake'), v), ...
    'pm_ay_g',      col(gg.ay, v), ...
    'pm_ax_accel_g',col(gg.ax_accel, v), ...
    'pm_ax_brake_g',col(gg.ax_brake, v));

r  = (0:0.05:1)';
GG = struct('ay_frac', r);
for vv = [8 15 22]
    ay = ay_limit(p, vv);
    GG.(sprintf('ax_accel_v%d_g', vv)) = arrayfun(@(x) ax_combined(p, vv, x*ay, 'accel'), r);
    GG.(sprintf('ax_brake_v%d_g', vv)) = arrayfun(@(x) ax_combined(p, vv, x*ay, 'brake'), r);
end
S.gg_at_speed = GG;

Rr = [4:1:20, 22:2:40, 45:5:100]';
S.corner_vs_radius = struct( ...
    'R_m',         Rr, ...
    'v_limit_mps', arrayfun(@(x) corner_speed(p, 1/x), Rr), ...
    'v_hold_mps',  arrayfun(@(x) corner_speed(p, 1/x, [], 'hold'), Rr));

% --- tire -----------------------------------------------------------------
Fz = (20:10:400)';
F  = tire_forces(p, Fz, [], zeros(size(Fz)));
[fD, fC, dSH] = arrayfun(@(x) tire_camber(p, x, 2), Fz);
S.tire_vs_load = struct( ...
    'Fz_lbf',      Fz, ...
    'mu_y',        col(F.mu_y, Fz), ...
    'Ca_lbf_deg',  col(F.Ca_lbf_deg, Fz), ...
    'Fy_max_lbf',  col(F.Fy_max_lbf, Fz), ...
    'mu_low',      mu_of_load(vd_set(p, 'tire_hiload', 'low'), Fz), ...
    'fD_g2',       fD, ...
    'fC_g2',       fC, ...
    'dSH_g2_deg',  dSH);

a  = (0:0.25:15)';
TC = struct('alpha_deg', a);
for Fzi = [50 100 176 250 310]
    Fi = tire_forces(p, Fzi, a, 0);
    TC.(sprintf('Fy_Fz%d_lbf', Fzi)) = col(Fi.Fy_lbf, a);
end
Fi = tire_forces(p, 176, a, 2);
TC.Fy_Fz176_g2_lbf = col(Fi.Fy_lbf, a);
S.tire_curves = TC;

% --- handling -------------------------------------------------------------
axg = (-1.0:0.1:0.5)';
K = zeros(size(axg));  Caf = K;  Car = K;
for i = 1:numel(axg)
    [K(i), info] = understeer_at(p, axg(i));
    Caf(i) = info.Ca_f;  Car(i) = info.Ca_r;
end
S.understeer_vs_ax = struct('ax_g', axg, 'K_deg_per_g', K, 'Ca_f_N_rad', Caf, 'Ca_r_N_rad', Car);

[~, i0] = understeer_at(p, 0);
vb = linspace(1, p.v_max, 100)';
Bm = bicycle_model(p, i0.Ca_f, i0.Ca_r, vb);
S.yaw_vs_speed = struct('v_mps', vb, 'yaw_gain_1ps', col(Bm.yaw_gain, vb), ...
                        'tau_slow_s', col(Bm.tau_slow, vb), 'zeta_eq', col(Bm.zeta_eq, vb));
end

function S = add_lap(S, name, p, s, k, closed)
s = s(:);  k = k(:);
if closed
    v = lap_sim(p, s, k, [], true);
else
    v = lap_sim(p, s, k, 0, false);
end
S.([name '_nodes']) = struct('s_m', s, 'kappa_1pm', k, 'v_mps', v(:));
D = lap_duty_cycle(p, v, s, k);
seg = struct('s_mid_m', s(1:end-1) + 0.5*diff(s));
f = fieldnames(D);
for i = 1:numel(f)
    x = D.(f{i});
    if isnumeric(x) && numel(x) == numel(s) - 1
        seg.(f{i}) = x(:);
    end
end
S.([name '_segments']) = seg;
end

function c = col(x, ref)
c = x(:) .* ones(numel(ref), 1);
end

function x = first(T)
f = fieldnames(T);
x = T.(f{1});
end

% =========================================================================
function report(R, B, S)
names = unique([fieldnames(B); fieldnames(S)], 'stable');
fprintf('\n%-28s %7s %4s %11s   %s\n', 'trace', 'points', 'ch', 'worst err', 'status');
for i = 1:numel(names)
    m = R(strcmp({R.trace}, names{i}));
    bad = m(~strcmp({m.status}, 'ok'));
    if isfield(S, names{i}), n = numel(first(S.(names{i}))); else, n = 0; end
    if isempty(bad), st = 'ok'; else, st = strjoin(unique({bad.status}), ', '); end
    fprintf('%-28s %7d %4d %11.2e   %s\n', names{i}, n, numel(m), max([m.err, 0]), st);
end

mv = R(strcmp({R.status}, 'moved'));
if ~isempty(mv)
    [~, o] = sort([mv.err], 'descend');
    mv = mv(o);
    fprintf('\nmoved, largest first (error as a fraction of the channel peak):\n');
    for i = 1:numel(mv)
        r = mv(i);
        axn = fieldnames(B.(r.trace));
        fprintf('  %-40s %9.2e  at %s = %-10.6g row %-5d %12.6g -> %-12.6g rms %.2e\n', ...
            [r.trace '.' r.channel], r.err, axn{1}, r.at, r.idx, r.b, r.g, r.rms);
    end
end
for st = {'resized', 'gone', 'added'}
    m = R(strcmp({R.status}, st{1}));
    for i = 1:numel(m)
        switch st{1}
            case 'resized'
                fprintf('  %-40s RESIZED  %d -> %d points\n', [m(i).trace '.' m(i).channel], m(i).b, m(i).g);
            case 'gone'
                fprintf('  %-40s GONE\n', [m(i).trace '.' m(i).channel]);
            case 'added'
                fprintf('  %-40s ADDED (not in the baseline until bless)\n', [m(i).trace '.' m(i).channel]);
        end
    end
end
cnt = @(s) nnz(strcmp({R.status}, s));
fprintf('---------------------------------------------------\n');
fprintf('%d channels: %d moved, %d resized, %d gone, %d added\n', ...
    numel(R), cnt('moved'), cnt('resized'), cnt('gone'), cnt('added'));
end

% =========================================================================
function write_set(refdir, S, car)
if ~exist(refdir, 'dir'), mkdir(refdir); end
old = dir(fullfile(refdir, '*.csv'));
for i = 1:numel(old)
    f = fullfile(refdir, old(i).name);
    fid = fopen(f, 'r');
    l = fgetl(fid);
    fclose(fid);
    if ischar(l) && strncmp(l, '# vd_traces', 11), delete(f); end
end
names = fieldnames(S);
for i = 1:numel(names)
    T = S.(names{i});
    c = fieldnames(T);
    X = cell2mat(cellfun(@(n) T.(n)(:), c', 'UniformOutput', false));
    f = fullfile(refdir, [names{i} '.csv']);
    fid = fopen(f, 'w');
    assert(fid > 0, 'vd_traces:write', 'cannot write %s', f);
    fprintf(fid, '# vd_traces baseline, car %s, trace %s. Regenerate with vd_traces(''bless''), never hand-edit.\n', car, names{i});
    fprintf(fid, '%s\n', strjoin(c', ','));
    fprintf(fid, [repmat('%.10g,', 1, numel(c) - 1) '%.10g\n'], X');
    fclose(fid);
end
end

function S = read_set(refdir)
S = struct();
L = dir(fullfile(refdir, '*.csv'));
for i = 1:numel(L)
    f = fullfile(refdir, L(i).name);
    fid = fopen(f, 'r');
    assert(fid > 0, 'vd_traces:read', 'cannot read %s', f);
    l = fgetl(fid);
    while ischar(l) && ~isempty(l) && l(1) == '#', l = fgetl(fid); end
    c = strsplit(strtrim(l), ',');
    X = textscan(fid, repmat('%f', 1, numel(c)), 'Delimiter', ',', 'CollectOutput', true);
    fclose(fid);
    X = X{1};
    T = struct();
    for j = 1:numel(c), T.(c{j}) = X(:, j); end
    [~, n] = fileparts(L(i).name);
    S.(n) = T;
end
end

function s = shortpath(f, root)
s = strrep(f, [root filesep], '');
end
