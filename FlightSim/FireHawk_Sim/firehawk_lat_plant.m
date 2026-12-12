function [A, B, info] = firehawk_lat_plant(fh)
%FIREHAWK_LAT_PLANT  Linear roll/yaw model built from geometry.
%   [A, B, info] = firehawk_lat_plant(fh)
%
%   x = [beta; p; r; phi] (rad, rad/s),  u = [da; dr] (rad)
%   beta  sideslip, + air from the right
%   p     roll rate, + right wing down       phi  bank, + right wing down
%   r     yaw rate, + nose right
%   da    aileron, + rolls right             dr   rudder, + nose right
%
%   Needs fh.aero from firehawk_plant. Uses fh.trim.theta if it exists.
%   Strip-theory and tail-volume estimates (Nelson ch. 3 and 5, Etkin & Reid ch. 5),
%   good to maybe 20-30% until AE has AVL or XFLR5 numbers.

g0 = 9.81;  V = fh.V;  a = fh.aero;
S = a.S;  b = fh.b_w;  qd = 0.5*fh.rho*V^2;  m = fh.mass;
CL = m*g0/(qd*S);                                   % lift coefficient in level flight at this speed
CD = fh.CD0 + a.k*CL^2;
if isfield(fh, 'trim') && isfield(fh.trim, 'theta'), th0 = fh.trim.theta; else, th0 = 0; end

%% Vertical tail
Sv   = fh.b_v*(fh.cr_v + fh.ct_v)/2;                % area [m^2]
lam  = fh.ct_v/fh.cr_v;
cbv  = (2/3)*fh.cr_v*(1 + lam + lam^2)/(1 + lam);   % its mean chord
ARv  = 1.55*fh.b_v^2/Sv;                            % effective aspect ratio (end-plate factor ~1.55)
a_v  = 2*pi*ARv/(ARv + 2);                          % lift slope [1/rad], same formula as the wing
x_acv = fh.x_le_v + 0.25*cbv;
lv   = x_acv - fh.x_cg;                             % arm from the CG [m]
Vv   = Sv*lv/(S*b);                                 % vertical tail volume coefficient
eta  = fh.eta_t;                                    % same dynamic-pressure ratio as the horizontal tail
zv   = fh.z_v;

%% Control effectiveness (thin-airfoil flap theory x 0.8, as for the elevator)
tha   = acos(2*fh.ca_ratio - 1);  tau_a = 0.8*(1 - (tha - sin(tha))/pi);
thr   = acos(2*fh.cr_ratio - 1);  tau_r = 0.8*(1 - (thr - sin(thr))/pi);

%% Coefficients (per rad; rates are per pb/2V and rb/2V)
% Sideslip
CYb_v = -eta*a_v*Sv/S;                              % side force of the vertical tail
CYb   = CYb_v - 0.10;                               % + fuselage side force (rough, small)
Cnb_v = eta*a_v*Vv;                                 % weathercock stability from the tail (+ = stable)
Cnb_f = -1.3*fh.fus_vol/(S*b);                      % the fuselage works against it
Cnb   = Cnb_v + Cnb_f;
Clb_d = -a.a_w*fh.dihedral/4;                       % dihedral effect, strip theory, rectangular wing
Clb_z = -1.2*sqrt(a.AR)*(fh.z_wing/b)*(2*fh.fus_d/b);               % wing height on the fuselage (fus_d = average fuselage diameter)
Clb_v = CYb_v*zv/b;                                 % vertical tail above the CG
Clb   = Clb_d + Clb_z + Clb_v;                      % (- = stable: rolls away from the sideslip)
% Roll rate
Clp   = -(2*pi/8)*a.AR/(a.AR + 4);                  % roll damping, lifting-line result for a finite wing
Cnp   = -CL/8;                                      % yaw from roll rate (wing lift tilts)
CYp   = 0;
% Yaw rate
CYr   = 2*eta*a_v*Vv;
Clr   = CL/4 - 2*(zv/b)*CYb_v*(lv/b);               % outer wing goes faster + tail above CG
Cnr   = -2*eta*a_v*Vv*(lv/b) - CD/4;                % yaw damping: tail + wing drag
% Ailerons (da = angle of each aileron, opposite directions)
Clda  = a.a_w*tau_a*(fh.ail_y2^2 - fh.ail_y1^2)/4 ... % strip theory over the aileron span ...
        * Clp/(-a.a_w/6);                           %   ... cut by the same finite-wing factor as the roll damping
Cnda  = -0.2*CL*Clda;                               % adverse yaw: the down aileron drags more
CYda  = 0;
% Rudder
CYdr  = -eta*a_v*tau_r*Sv/S;                        % + rudder (nose right) pushes the tail left
Cndr  = -CYdr*lv/b;
Cldr  =  CYdr*zv/b;

%% Dimensional derivatives
Yb = qd*S*CYb/m;            Yp = qd*S*b*CYp/(2*m*V);        Yr = qd*S*b*CYr/(2*m*V);
Lb = qd*S*b*Clb/fh.Ixx;     Lp = qd*S*b^2*Clp/(2*fh.Ixx*V); Lr = qd*S*b^2*Clr/(2*fh.Ixx*V);
Nb = qd*S*b*Cnb/fh.Izz;     Np = qd*S*b^2*Cnp/(2*fh.Izz*V); Nr = qd*S*b^2*Cnr/(2*fh.Izz*V);
Yda = qd*S*CYda/m;          Ydr = qd*S*CYdr/m;
Lda = qd*S*b*Clda/fh.Ixx;   Ldr = qd*S*b*Cldr/fh.Ixx;
Nda = qd*S*b*Cnda/fh.Izz;   Ndr = qd*S*b*Cndr/fh.Izz;

A = [ Yb/V   Yp/V   Yr/V - 1   g0*cos(th0)/V ;
      Lb     Lp     Lr         0             ;
      Nb     Np     Nr         0             ;
      0      1      tan(th0)   0             ];
B = [ Yda/V  Ydr/V ;
      Lda    Ldr   ;
      Nda    Ndr   ;
      0      0     ];

info = struct('Sv', Sv, 'ARv', ARv, 'a_v', a_v, 'lv', lv, 'Vv', Vv, 'tau_a', tau_a, 'tau_r', tau_r, ...
    'CL', CL, 'CYb', CYb, 'Clb', Clb, 'Clb_d', Clb_d, 'Clb_z', Clb_z, 'Clb_v', Clb_v, ...
    'Cnb', Cnb, 'Cnb_v', Cnb_v, 'Cnb_f', Cnb_f, 'Clp', Clp, 'Cnp', Cnp, 'CYr', CYr, 'Clr', Clr, 'Cnr', Cnr, ...
    'Clda', Clda, 'Cnda', Cnda, 'CYdr', CYdr, 'Cndr', Cndr, 'Cldr', Cldr, ...
    'Lb', Lb, 'Lp', Lp, 'Lr', Lr, 'Nb', Nb, 'Np', Np, 'Nr', Nr, 'Lda', Lda, 'Nda', Nda, 'Ldr', Ldr, 'Ndr', Ndr, ...
    'Yb', Yb, 'Ydr', Ydr, 'th0', th0);
end
