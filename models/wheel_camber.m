function [g] = wheel_camber(p, v, ay)
%WHEEL_CAMBER Computes the camber of each wheel from roll and heave 
%  Returns g.fo g.fi g.ro g.ri in the tire_camber (front - rear, inside -
%  outside)
%  camber in degrees, v in m/s, ay in m/s^2
%   [g] = wheel_camber(p, v, ay)
% Helpful lean is positive, towards the center of the corner while 
% the SAE convention is negative when the tire leans towards the car

% Roll is the side to side leaning of the car along its front to back
% longitudinal axis. It happens when there is lateral acceleration (ie
% during cornering) and when there is a roll arm lever - distance between
% the CG and the longitudinal roll axis
% Heave is the vertical up and down movement of the car, without any roll
% or rottation due to downforce.

% This function computes the roll angle according to ay and the heave at
% the given speed given by downforce from road_loads. The heave is
% different for each axle.
% It then computes the wheel travel for each wheel during cornering and
% then the camber change from each wheel travel.

R = road_loads(p, v); % downforce at this speed

% roll
phi = p.m_sprung * ay * p.h_roll / (p.K_roll_f + p.K_roll_r); % roll angle
phi_rad = phi * pi/180;

% heave
c_f = p.aero_df_front * R.DF / (2*p.k_wheel_f) * 1000; % to get [mm]
c_r = (1 - p.aero_df_front) * R.DF / (2 * p.k_wheel_r) * 1000;


% wheel travel

% wheel travel from roll
roll_f = p.t_f/2 * tan(phi_rad) * 1000; % to get [mm]
roll_r = p.t_r/2 * tan(phi_rad) * 1000;

tr_fo = c_f + roll_f;   
tr_fi = c_f - roll_f;
tr_ro = c_r + roll_r;  
tr_ri = c_r - roll_r;


% Camber SAE-convention [deg]
gam_fo = p.camber_static_f + phi + p.kc_f * tr_fo;
gam_fi = p.camber_static_f - phi + p.kc_f * tr_fi;
gam_ro = p.camber_static_r + phi + p.kc_r * tr_ro;
gam_ri = p.camber_static_r - phi + p.kc_r * tr_ri;

% Helpful lean
g.fo = -gam_fo; 
g.fi = gam_fi;  % g.fi = +gam_fi
g.ro = -gam_ro;  
g.ri = gam_ri;  % g.ri = +gam_ri

g.phi = phi;     
g.travel_mm = [tr_fo tr_fi tr_ro tr_ri];
end