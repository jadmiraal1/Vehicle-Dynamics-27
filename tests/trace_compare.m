function [pass, R] = trace_compare(B, G, tol)
if nargin < 3 || isempty(tol), tol = 1e-6; end

R = mk('', '', '');
R = R([]);
tb = fieldnames(B);
tg = fieldnames(G);
for i = 1:numel(tb)
    tn = tb{i};
    if ~isfield(G, tn)
        R(end+1) = mk(tn, '*', 'gone');
        continue
    end
    Bt = B.(tn);  Gt = G.(tn);
    cb = fieldnames(Bt);
    cg = fieldnames(Gt);
    ax = Bt.(cb{1})(:);
    for j = 1:numel(cb)
        cn = cb{j};
        if ~isfield(Gt, cn)
            R(end+1) = mk(tn, cn, 'gone');
            continue
        end
        R(end+1) = channel(tn, cn, Bt.(cn)(:), Gt.(cn)(:), ax, tol);
    end
    for j = 1:numel(cg)
        if ~isfield(Bt, cg{j}), R(end+1) = mk(tn, cg{j}, 'added'); end
    end
end
for i = 1:numel(tg)
    if ~isfield(B, tg{i}), R(end+1) = mk(tg{i}, '*', 'added'); end
end

pass = ~any(ismember({R.status}, {'moved', 'resized', 'gone'}));
end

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
