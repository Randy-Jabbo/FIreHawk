function [A, B, info] = firehawk_plant(fh)
%FIREHAWK_PLANT  Linear pitch model built from geometry.
%   [A, B, info] = firehawk_plant(fh)
%
%   x = [du (m/s); alpha (rad); q (rad/s); theta (rad)],  u = de (rad), + nose up
%   info holds the intermediate numbers (areas, neutral point, static margin, coefficients).
%
%   Small-perturbation equations from Nelson, "Flight Stability and Automatic Control":
%     lift slope  a = 2*pi*AR/(AR+2),  downwash  deps/dalpha = 2*a_w/(pi*AR)
%     elevator effectiveness from thin-airfoil theory x 0.8
%     fuselage shifts the neutral point by fh.dhn_fus
%   +de pushes the tail down, so it also removes a little lift (info.CLde, positive).

g0 = 9.81;
V  = fh.V;
q  = 0.5 * fh.rho * V^2;               % dynamic pressure [Pa]
m  = fh.mass;
I  = fh.Iyy;

%% Wing: straight center section (chord cr_w out to y_brk), then a taper to ct_w
%  Leading edge is straight (unswept), so the MAC's leading edge is at x_le_w.
hb   = fh.b_w/2;  yb = fh.y_brk;
cr   = fh.cr_w;   cb = fh.cb_w;   ct = fh.ct_w;
S    = 2*( yb*(cr+cb)/2 + (hb-yb)*(cb+ct)/2 );                  % area [m^2]
c2   = yb*(cr^2+cr*cb+cb^2)/3 + (hb-yb)*(cb^2+cb*ct+ct^2)/3;    % integral of chord^2, one side
cbar = 2*c2 / S;                                                % mean aero chord [m]
AR   = fh.b_w^2 / S;                                            % aspect ratio
a_w  = 2*pi*AR / (AR + 2);                                      % wing lift slope [1/rad]

%% Horizontal tail: tapered from cr_t (root) to ct_t (tip), unswept leading edge
St   = fh.b_t * (fh.cr_t + fh.ct_t) / 2;
lt_r = fh.ct_t / fh.cr_t;
ctb  = (2/3) * fh.cr_t * (1 + lt_r + lt_r^2) / (1 + lt_r);      % tail mean aero chord
ARt  = fh.b_t^2 / St;
a_t  = 2*pi*ARt / (ARt + 2);
deps = 2*a_w / (pi*AR);                                         % downwash gradient
CLa  = a_w + fh.eta_t*a_t*(St/S)*(1 - deps);                    % whole-aircraft lift slope [1/rad]

%% Neutral point and static margin
%  Moments about the CG, wing + tail:  Cm_alpha = CLa*(h - hn), which gives
%     hn = h_wing_ac + eta_t*VH*(a_t/CLa)*(1 - deps)     (VH uses wing AC -> tail AC)
%  CLa is the whole-aircraft lift slope, so Cm_alpha = -CLa*SM below is exact.
x_acw = fh.x_le_w + 0.25*cbar;          % wing aerodynamic center [m from nose]
x_act = fh.x_le_t + 0.25*ctb;           % tail aerodynamic center
VH    = St * (x_act - x_acw) / (S*cbar);                        % tail volume coefficient
hn    = 0.25 + fh.eta_t*VH*(a_t/CLa)*(1 - deps) + fh.dhn_fus;   % NP as fraction of MAC
x_np  = fh.x_le_w + hn*cbar;                                    % NP [m from nose]
SM    = (x_np - fh.x_cg) / cbar;        % static margin: + stable, - unstable

%% Elevator effectiveness (thin-airfoil flap theory, 0.8 real-world factor)
thf   = acos(2*fh.ce_ratio - 1);
tau_e = 0.8 * (1 - (thf - sin(thf))/pi);

%% Nondimensional coefficients
CL0  = m*g0 / (q*S);                            % trim lift coefficient
k    = 1 / (pi*fh.e*AR);
CD   = fh.CD0 + k*CL0^2;                        % trim drag coefficient
CDa  = 2*k*CL0*CLa;
CMa  = -CLa * SM;                               % > 0 when CG is behind the NP
lt   = x_act - fh.x_cg;                         % tail arm from CG
VHc  = St*lt / (S*cbar);
CMq  = -2*fh.eta_t*a_t*VHc*(lt/cbar);           % pitch damping from the tail
CMad = CMq * deps;                              % downwash lag
CMde = fh.eta_t*a_t*VHc*tau_e;                  % elevator power (nose-up +)
CLde = fh.eta_t*a_t*(St/S)*tau_e;               % lift LOST per rad of nose-up elevator (size, +)

%% Dimensional derivatives
Xu  = -2*CD*q*S / (m*V);
Xa  = (CL0 - CDa)*q*S / m;
Zu  = -2*g0 / V^2;                              % (alpha equation, already / V)
Za  = -(CLa + CD)*q*S / (m*V);
Ma  = CMa*q*S*cbar / I;
Mq  = (CMq + CMad)*q*S*cbar^2 / (2*V*I);
Mde = CMde*q*S*cbar / I;
Zde = CLde*q*S / (m*V);                         % + : less lift, so alpha rises (same sign as firehawk_eom)

A = [ Xu  Xa  0   -g0 ;
      Zu  Za  1    0  ;
      0   Ma  Mq   0  ;
      0   0   1    0  ];
B = [ 0 ; Zde ; Mde ; 0 ];

info = struct('S', S, 'cbar', cbar, 'St', St, 'AR', AR, 'a_w', a_w, 'a_t', a_t, ...
    'deps', deps, 'VH', VH, 'x_np', x_np, 'SM', SM, 'tau_e', tau_e, ...
    'CL0', CL0, 'CD', CD, 'CLa', CLa, 'CMa', CMa, 'CMq', CMq, 'CMde', CMde, ...
    'CMad', CMad, 'CLde', CLde, 'k', k, ...
    'Xu', Xu, 'Za', Za, 'Ma', Ma, 'Mq', Mq, 'Mde', Mde, 'q', q);
end
