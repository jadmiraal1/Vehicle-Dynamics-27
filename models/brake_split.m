function [ok, locks, Fx] = brake_split(p, R, D, capF, capR, F_ext)
% BRAKE_SPLIT  Can the brakes slow the car at D [m/s^2] without an axle
% exceeding its grip?
%   [ok, locks, Fx] = brake_split(p, R, D, capF, capR, F_ext)
%
%   R      road_loads at this speed (inertias, driveline drag)
%   capF, capR  most braking force each axle's tires can give [N]
%               (already reduced for any cornering load)
%   F_ext  resistances acting through road or air that help the tires:
%          drag, rolling resistance, cornering slip drag [N]
%   ok     true if neither axle is over its limit
%   locks  '' if ok, otherwise the axle that goes over first: 'front',
%          'rear', or 'both' (ideal model, where both reach it together)
%   Fx     [front rear] braking force at the tires [N]
%
% Road force the tires must give (Newton, whole car):  F_tire = m*D - F_ext
%
% p.brake_model
%   'ideal'  every axle at its own limit at once: the best any bias can do.
%            ok = F_tire <= capF + capR.
%   'fixed'  p.brake_bias_f is the FRONT SHARE OF BRAKE TORQUE, i.e. what a
%            balance bar sets. Torque is not the same split as tire force,
%            because the brakes also slow the spinning parts. Per wheel:
%                I*alpha = T_brake - Fx*Re      (alpha = D/Re)
%            so each axle's tire force is its brake torque minus what its
%            own inertia absorbs. The rear brakes also slow the motor rotor
%            (through the chain), and driveline drag helps them. Net: on
%            TR27, 0.65 torque front puts about 0.69 of the TIRE force on
%            the front.

F_tire = p.m*D - F_ext;
locks  = '';

switch p.brake_model
case 'ideal'
    ok = F_tire <= capF + capR;
    Fx = max(F_tire,0) * [capF capR] / max(capF + capR, eps);
    if ~ok, locks = 'both'; end

case 'fixed'
    b = p.brake_bias_f;
    if ~(isscalar(b) && b >= 0 && b <= 1)
        error('brake_split:bias', 'p.brake_bias_f must be a number in [0, 1] (got %g).', b);
    end
    alpha = D / p.Re;                           % wheel angular deceleration [rad/s^2]
    T_dl  = R.F_dl * p.Re;                      % driveline drag torque at the rear wheels [N*m]
    % Total brake torque that makes the tire forces add up to F_tire:
    T = F_tire*p.Re + (R.I_f + R.I_r)*alpha - T_dl;
    T = max(T, 0);                              % slowing down without the brakes
    Fxf = ( b   *T          - R.I_f*alpha) / p.Re;
    Fxr = ((1-b)*T + T_dl   - R.I_r*alpha) / p.Re;
    Fx  = [Fxf Fxr];
    uf = abs(Fxf) / max(capF, eps);             % grip used, 1 = at the limit
    ur = abs(Fxr) / max(capR, eps);
    ok = uf <= 1 && ur <= 1;
    if ~ok
        if uf >= ur, locks = 'front'; else, locks = 'rear'; end
    end

otherwise
    error('brake_split:model', 'p.brake_model must be ''ideal'' or ''fixed'' (got ''%s'').', p.brake_model);
end
end
