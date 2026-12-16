function ax_g = ax_limit(p, v, mode)
% AX_LIMIT  Straight-line longitudinal limit [g] at speed v.
%   ax_g = ax_limit(p, v, 'accel' | 'brake')
%
% p.long_model selects the tier:
%   'pointmass'  returns gg_envelope's edges (constant mu, ideal brake split)
%   'axle'       prices longitudinal load transfer with the load-sensitive
%                tire (mu_of_load) on each axle
%   'combined'   same as 'axle' here: with no lateral demand the two are
%                identical. The friction-ellipse coupling lives in ax_combined.
%
% 'accel' assumes rear-wheel drive and is capped by the motor (gg_envelope).
% 'brake' follows p.brake_model (see brake_split): 'fixed' uses the car's
% brake-torque split p.brake_bias_f and stops when the first axle reaches its
% grip; 'ideal' puts every axle at its limit at once (the upper bound).
%
% Tire demand vs motor demand (see road_loads): the tires carry m*a plus the
% road/air resistances; the spinning parts are the motor's and brakes' job.

model = 'axle';
if isfield(p, 'long_model') && ~isempty(p.long_model)
    model = lower(p.long_model);
end
if strcmp(model, 'combined'), model = 'axle'; end

G = gg_envelope(p, v);

if strcmp(model, 'pointmass')
    if strcmp(mode, 'accel'), ax_g = G.ax_accel; else, ax_g = G.ax_brake; end
    return;
elseif ~strcmp(model, 'axle')
    error('ax_limit:badModel', ...
          'p.long_model = ''%s'' not recognized - use ''axle'', ''combined'' or ''pointmass''.', model);
end
if ~strcmpi(p.drive, 'RWD')
    error('ax_limit:drive', ['The axle tier models rear-wheel drive only; ' ...
          'p.drive = ''%s''. Use p.long_model = ''pointmass''.'], p.drive);
end

% Trial loads past the fitted tire range are expected inside the search;
% mu_of_load handles them. Silence its warnings for this call only.
w1 = warning('off', 'mu_of_load:beyondDonorCoverage');
w2 = warning('off', 'mu_of_load:belowFloor');
restore1 = onCleanup(@() warning(w1.state, w1.identifier)); %#ok<NASGU>
restore2 = onCleanup(@() warning(w2.state, w2.identifier)); %#ok<NASGU>

N_PER_LBF = p.N_PER_LBF;
R      = road_loads(p, v);
dW_per_a = p.m * p.h_cg / p.L;                  % axle load transfer per m/s^2

switch mode
case 'accel'
    % Traction at the transferred rear load. The rear tires push the car
    % (m*a), the air and rolling resistance (F_ext), and spin up the front
    % wheels (R.m_trac includes them). The loop a -> rear load -> a is a
    % contraction (gain mu*m*h/(L*m_trac) ~ 0.3), so 12 passes converge to
    % well below 1e-6.
    a = 8;                                      % [m/s^2] starting guess
    for it = 1:12
        Nr   = R.Nr + dW_per_a*a;
        mu_t = p.k_trac * mu_of_load(p, Nr/2/N_PER_LBF) * p.mu_anisotropy;
        a    = max((mu_t*Nr - R.F_ext) / R.m_trac, 0);
    end
    ax_g = min(a / p.g, G.ax_motor);

case 'brake'
    % Bisect on deceleration D [m/s^2]: past the limit an axle is over its
    % grip, below it neither is, so the test changes once.
    cap_ok = @(D) brake_ok_straight(p, R, D, dW_per_a, N_PER_LBF);
    lo = 0;  hi = 30;
    while cap_ok(hi) && hi < 400                % widen if the car can beat the bracket
        lo = hi;  hi = 2*hi;
    end
    for it = 1:30
        D = (lo + hi)/2;
        if cap_ok(D), lo = D; else, hi = D; end
    end
    ax_g = lo / p.g;

otherwise
    error('ax_limit:badMode', 'mode must be ''accel'' or ''brake''.');
end
end

function ok = brake_ok_straight(p, R, D, dW_per_a, N_PER_LBF)
% Straight-line braking at D: per-axle grip at the transferred loads, then
% brake_split decides whether the brakes' split keeps both axles within it.
[capF, capR] = brake_axle_caps(p, R, dW_per_a*D, N_PER_LBF);
ok = brake_split(p, R, D, capF, capR, R.F_ext);
end


function [capF, capR] = brake_axle_caps(p, R, dW, N_PER_LBF)
% Longitudinal grip of each axle [N] with dW moved from rear to front.
Wf = R.Nf + dW;
Wr = R.Nr - dW;
if Wr <= 0                                      % rear lifted: front does it all
    capF = mu_of_load(p, Wf/2/N_PER_LBF) * Wf * p.mu_anisotropy;
    capR = 0;
else
    mu2  = mu_of_load(p, [Wf Wr]/2/N_PER_LBF);
    capF = mu2(1) * Wf * p.mu_anisotropy;       % lateral fit -> longitudinal
    capR = mu2(2) * Wr * p.mu_anisotropy;
end
end
