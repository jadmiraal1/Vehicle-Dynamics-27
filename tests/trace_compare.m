function [pass, R] = trace_compare(B, G, tol)
% TRACE_COMPARE  Compare two sets of traces channel by channel, point by point.
%   [pass, R] = trace_compare(B, G)        tolerance 1e-6
%   [pass, R] = trace_compare(B, G, tol)
%
% B (baseline) and G (now) hold one field per trace. Each trace is a struct
% of equal-length column vectors; its first field is the axis (s, t, v, ...)
% used to say where a difference is.
%
% A channel's error at each point is |g - b| divided by the channel's scale,
% max|b| over the finite baseline values (1 if they are all zero). Dividing
% by the peak rather than by each b keeps a zero crossing (thrust, ax) from
% reading as an infinite change. A channel has moved when its largest error
% exceeds tol. NaN and Inf count as equal only where the baseline holds the
% same value; anywhere else they give an infinite error.
%
% R has one element per channel:
%   trace, channel  names
%   status   'ok' | 'moved' | 'resized' (point count changed) | 'gone' |
%            'added' (in G only: not a failure, the baseline lacks it)
%   err      largest error, as a fraction of scale (NaN if not compared)
%   rms      RMS error, same units
%   idx      point of the largest error;  at  the baseline axis value there
%   b, g     baseline and current value there; for 'resized', the point counts
% A trace present on one side only gives one element with channel '*'.
% pass is true when no element is moved, resized or gone.

if nargin < 3 || isempty(tol), tol = 1e-6; end

R = mk('', '', '');
R = R([]);
tb = fieldnames(B);
tg = fieldnames(G);
for i = 1:numel(tb)
    tn = tb{i};
    if ~isfield(G, tn)
        R(end+1) = mk(tn, '*', 'gone'); %#ok<AGROW>
        continue
    end
    Bt = B.(tn);  Gt = G.(tn);
    cb = fieldnames(Bt);
    cg = fieldnames(Gt);
    ax = Bt.(cb{1})(:);
    for j = 1:numel(cb)
        cn = cb{j};
        if ~isfield(Gt, cn)
            R(end+1) = mk(tn, cn, 'gone'); %#ok<AGROW>
            continue
        end
        R(end+1) = channel(tn, cn, Bt.(cn)(:), Gt.(cn)(:), ax, tol); %#ok<AGROW>
    end
    for j = 1:numel(cg)
        if ~isfield(Bt, cg{j}), R(end+1) = mk(tn, cg{j}, 'added'); end %#ok<AGROW>
    end
end
for i = 1:numel(tg)
    if ~isfield(B, tg{i}), R(end+1) = mk(tg{i}, '*', 'added'); end %#ok<AGROW>
end

pass = ~any(ismember({R.status}, {'moved', 'resized', 'gone'}));
end

% =========================================================================
function r = channel(tn, cn, b, g, ax, tol)
if numel(b) ~= numel(g)
    r = mk(tn, cn, 'resized');
    r.b = numel(b);  r.g = numel(g);
    return
end
r = mk(tn, cn, 'ok');
if isempty(b)
    r.err = 0;  r.rms = 0;
    return
end
scale = max(abs(b(isfinite(b))));
if isempty(scale) || scale == 0, scale = 1; end
same = (b == g) | (isnan(b) & isnan(g));
e = abs(g - b) / scale;
e(same) = 0;
e(~same & ~(isfinite(b) & isfinite(g))) = Inf;
[r.err, r.idx] = max(e);
r.rms = sqrt(mean(e.^2));
if numel(ax) == numel(b), r.at = ax(r.idx); end
r.b = b(r.idx);  r.g = g(r.idx);
if r.err > tol, r.status = 'moved'; end
end

function r = mk(tn, cn, status)
r = struct('trace', tn, 'channel', cn, 'status', status, 'err', NaN, ...
           'rms', NaN, 'idx', NaN, 'at', NaN, 'b', NaN, 'g', NaN);
end
