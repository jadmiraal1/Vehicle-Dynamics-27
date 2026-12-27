function out = run_suspension_camber_targets(p)
% RUN_SUSPENSION_CAMBER_TARGETS How sensitive grip is to roll stiffness
% through camber
% Camber is now computed from roll and heave instead of being typed
% (models\wheel_camber.m)
% Total roll stiffness influences the roll angle which influences camber
% which in turn influences grip. This study scales the total roll stiffness
% and finds out the lateral limit given at that stiffness.

% out = run_suspension_camber_targets(p)

if nargin < 1 || isempty(p)
    p = vehicle_params();
end
vd_warn('reset');

V_CORNER = 15; % 15m/s
K = [0.50 0.75 1.00 1.50 2.00]; % roll stiffness multiplier


% TR26
if ~isfield(p, 'K_roll_f') || ~all(isfinite([p.K_roll_f p.K_roll_r p.k_wheel_f p.k_wheel_r]))
    fprintf(2, '\nSuspension: this car has no suspension inputs (NaN in its config).\n');
    out = struct('status', 'no suspension data');
    return
end

p_camber = vd_set(p, 'suspension_model', 'computed');
n = numel(K);
ay = zeros(n, 1); 
phi = zeros(n, 1);  
gam = zeros(n, 4);  
lim = cell(n, 1);

for i = 1:n
 q = vd_set(p_camber, 'K_roll_f', K(i)*p_camber.K_roll_f, 'K_roll_r', K(i)*p_camber.K_roll_r );
 G = axle_grip(q, V_CORNER);
 ay(i)    = G.ay_lim_g;
 phi(i)   = G.camber.phi;
 gam(i,:) = [G.camber.fo G.camber.fi G.camber.ro G.camber.ri];
 lim{i}   = G.limiting;
end

ay_typed = axle_grip(vd_set(p, 'suspension_model', 'typed'), V_CORNER).ay_lim_g;
fprintf('\nRoll stiffness - %s  (tire %s)\n', p.car, p.tire_id);
fprintf('  Lateral limit at %.0f m/s vs total roll stiffness (camber from roll and heave)\n', V_CORNER);
fprintf('    %-8s %-10s %-9s %-9s %-12s %s\n', 'x config', 'roll [deg]', 'fo [deg]', 'fi [deg]', 'lateral [g]', 'change');
for i = 1:n
    fprintf('    %-8.2f %-10.2f %-9.2f %-9.2f %-12.3f %+.2f %%\n', K(i), phi(i), ...
        gam(i,1), gam(i,2), ay(i), 100*(ay(i)/ay(3) - 1));
end
fprintf('\n');
vd_row('Lateral limit, config stiffness', sprintf('%.3f g', ay(3)), ...
    sprintf('%+.2f %% vs typed (zero) camber', 100*(ay(3)/ay_typed - 1)));
vd_row('Roll angle at the limit', sprintf('%.2f deg', phi(3)));
vd_row('Lateral limit, half / double stiffness', ...
    sprintf('%+.2f %% / %+.2f %%', 100*(ay(1)/ay(3) - 1), 100*(ay(end)/ay(3) - 1)));
vd_row('Axle that saturates first', lim{3}); 

fprintf(['Assumes: camber computed from models\wheel_camber.m with PROVISIONAL\n'...
         '         suspension inputs (roll stiffness, wheel rate, camber per mm\n'...
         '         static camber). LLTD stays the typed value, so roll stiffness \n'...
         '         reaches grip only through camber. The roll angle also has no weight\n'...
         '         term. The camber effect on the tire is the TTC fit (see run_camber_targets).\n']...
         );

out.K = K;
out.ay = ay;
out.phi = phi;
out.gam = gam;
out.ay_typed = ay_typed;


