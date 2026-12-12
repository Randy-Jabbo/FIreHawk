function [xdot, aux] = firehawk_eom_wind(x, de, thr, fh, wind, bank)
%FIREHAWK_EOM_WIND  Nonlinear pitch-plane equations of motion with wind.
%   [xdot, aux] = firehawk_eom_wind(x, de, thr, fh, wind)
%   [xdot, aux] = firehawk_eom_wind(x, de, thr, fh, wind, bank)
%
%   x    = [V; alpha; q; theta; h; xpos; w]
%          airspeed [m/s], angle of attack [rad], pitch rate [rad/s], pitch [rad],
%          height and distance over the ground [m], prop speed [rad/s]
%   de   = elevator [rad], + nose up.   thr = throttle 0..1
%   wind = [Wx; Wh; Wxdot; Whdot; qg]  tailwind and updraft [m/s], their rates [m/s^2],
%          pitch-rate gust [rad/s]. Built by firehawk_gust.
%   bank = [phi; p]  bank angle [rad] and roll rate [rad/s]. Optional. The turn is taken
%          as coordinated, so only L*cos(phi) holds the plane up.
%   aux  = [thrust N; battery power W; prop rpm; CL; motor current A; shaft power W]
%
%   Forces are in wind axes. A steady wind only moves the plane over the ground;
%   only changing wind (gusts) disturbs it.
%   Also called from Simulink MATLAB Function blocks, so keep it codegen friendly.

g0 = 9.81;
a  = fh.aero;

V   = max(x(1), 1);        % guard against divide-by-zero
alf = x(2);
q   = x(3);
th  = x(4);
w   = x(7);
if nargin < 6, bank = [0; 0]; end
phi = bank(1);  p = bank(2);
if phi == 0
    gam = th - alf;        % flight-path angle through the air (+ = climbing)
else                       % banked: the nose-to-airflow geometry is 3D
    gam = asin(min(max(cos(alf)*sin(th) - sin(alf)*cos(phi)*cos(th), -1), 1));
end
r = g0*sin(phi)*cos(th)/V; % yaw rate of a coordinated turn at this bank angle [rad/s]
Wx  = wind(1);  Wh  = wind(2);      % wind: + tailwind, + updraft [m/s]
Wxd = wind(3);  Whd = wind(4);      % how fast the wind is changing [m/s^2]
qg  = wind(5);                      % pitch-rate gust [rad/s]: the tail meets a gust later than the wing

%% Aerodynamics (same coefficients as the linear model)
qbar = 0.5*fh.rho*V^2;
%  Stall model for the NACA 4412 (XFOIL, Re 150k-400k): lift rounds over to CLmax
%  (fh.stall_p), holds for a few degrees, then fades to flat-plate lift (fh.stall_drop,
%  fh.stall_w). Drag rises by fh.cd_sep per rad past stall.
%  Post-stall blend from Beard & McLain ch. 4. Flat plate: CN = 2.2*sin(alpha).
%  fh.flap and fh.brake run 0 to 1 and shift lift, CLmax, drag and Cm.
ar     = alf - fh.alpha0L + (fh.flap*fh.flap_dCL + fh.brake*fh.brake_dCL)/a.CLa;   % angle of attack from zero lift (flaps and airbrakes shift it)
CL_lin = a.CLa*ar - a.CLde*de;                      % linear lift. +de pushes the tail down, so it removes a little lift.
%  Ground effect (fh.ge_on): induced drag drops and lift rises near the ground.
%  ge = fraction of induced drag left (McCormick).
ge = 1;
if fh.ge_on
    hw = max(x(5) - fh.h_gnd + fh.ge_zw, 0.05)/fh.b_w;          % wing height above the ground, in spans
    ge = (16*hw)^2/(1 + (16*hw)^2);
    CL_lin = CL_lin*(1 + 2/a.AR)/(1 + ge*2/a.AR);
end
CLmx   = fh.CLmax + fh.flap*fh.flap_dCLmax + fh.brake*fh.brake_dCLmax;             % maximum lift in this setup
ar_st  = CLmx/a.CLa;                                % stall angle, from zero lift
CL_att = CL_lin/(1 + abs(CL_lin/CLmx)^fh.stall_p)^(1/fh.stall_p);                  % rounds over and levels off at CLmax
zs     = min(max(-(abs(ar) - ar_st - fh.stall_drop)/fh.stall_w, -50), 50);
sig    = 1/(1 + exp(zs));                           % 0 while the flow is attached, 1 when fully stalled
CL     = (1 - sig)*CL_att + sig*1.1*sin(2*ar);      % fully stalled: flat-plate lift
zd     = min(max((abs(ar) - 1.08*ar_st)/fh.stall_w, -50), 50);
dCDs   = fh.cd_sep*fh.stall_w*log(1 + exp(zd));     % separation drag: 0 below the stall angle, then a steady climb
CD     = (1 - sig)*(fh.CD0 + ge*a.k*CL_att^2 + dCDs) + sig*(fh.CD0 + 2.2*sin(ar)^2) ...
         + fh.flap*fh.flap_dCD + fh.brake*fh.brake_dCD;
Cm = fh.Cm0 + fh.flap*fh.flap_dCm + fh.brake*fh.brake_dCm + a.CMa*(alf - fh.alpha0L) ...
     + (a.CMq + a.CMad)*(q + qg)*a.cbar/(2*V) + a.CMde*de;   % damping acts on pitch rate relative to the air
L = qbar*a.S*CL;
D = qbar*a.S*CD;
M = qbar*a.S*a.cbar*Cm;

%% Propeller (APC data: thrust and power coefficients vs advance ratio J)
n  = max(w, 10)/(2*pi);                         % rev/s
Dp = fh.prop_D_in*0.0254;                       % diameter [m]
J  = min(max(V/(n*Dp), fh.prop_J(1)), fh.prop_J(end));
CT = interp1(fh.prop_J, fh.prop_CT, J);
CP = interp1(fh.prop_J, fh.prop_CP, J);
T  = CT*fh.rho*n^2*Dp^4;                        % thrust [N]
Pp = CP*fh.rho*n^3*Dp^5;                        % shaft power [W]
Qp = Pp/(2*pi*n);                               % prop torque [N*m]

%% Motor (DC motor model) and ESC
Kv = fh.motor_kv*2*pi/60;                       % [rad/s per V]
Vm = thr*fh.V_bus;                              % average motor voltage
Im = (Vm - w/Kv)/fh.motor_R;                    % motor current
Qm = (Im - fh.motor_I0)/Kv;                     % motor torque (Kt = 1/Kv)
Pb = max(Vm*Im, 0)/fh.eta_esc;                  % power from the battery

%% Equations of motion
xdot = zeros(7,1);
%  V and alpha are relative to the air, so changing wind adds the Wxd, Whd terms.
xdot(1) = (T*cos(alf) - D)/fh.mass - g0*sin(gam) - (Wxd*cos(gam) + Whd*sin(gam));
xdot(2) = q - (T*sin(alf) + L)/(fh.mass*V) + g0*cos(gam)*cos(phi)/V + (Whd*cos(gam) - Wxd*sin(gam))/V;
xdot(3) = M/fh.Iyy + (fh.Izz - fh.Ixx)*p*r/fh.Iyy;     % second term: roll-yaw coupling in a turn
xdot(4) = q*cos(phi) - r*sin(phi);                      % pitch angle changes slower than the body pitch rate when banked
xdot(5) = V*sin(gam) + Wh;         % height and distance are over the ground, so the wind adds directly
xdot(6) = V*cos(gam) + Wx;
xdot(7) = (Qm - Qp)/fh.J_rotor;

aux = [T; Pb; 60*n; CL; Im; Pp];
end
