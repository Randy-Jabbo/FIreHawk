function [S, J] = firehawk_sitl_step(S, pwm, dt, fh, LT, W)
%FIREHAWK_SITL_STEP  Advance FireHawk one SITL frame, pitch and roll/yaw.
%   [S, J] = firehawk_sitl_step(S, pwm, dt, fh, LT)
%   [S, J] = firehawk_sitl_step(S, pwm, dt, fh, LT, W)      with wind and gusts
%
%   S     state. Create with S = firehawk_sitl_step([], [], 0, fh, LT).
%         S.x   [V; alpha; q; theta; h; xpos; prop speed]
%         S.xl  [sideslip; roll rate; yaw rate; bank]
%         S.psi heading [rad], S.N, S.E position [m], S.srv surfaces [de; da; dr]
%   pwm   ArduPlane servo outputs [us]: 1 aileron, 2 elevator, 3 throttle, 4 rudder
%   dt    frame length [s]
%   LT    roll/yaw model table (firehawk_sitl_lat_table)
%   J     sensor readings in ArduPilot's JSON format
%   W     optional wind: W.wN, W.wE steady wind north/east [m/s], W.G gust table
%         (firehawk_gust), W.vg side gust [m/s] every W.G.dt
%
%   Steady wind is added to ground velocity and position only. Gusts go into the pitch
%   model as in firehawk_wind_check; a side gust enters roll/yaw as sideslip.
%   The roll/yaw model gives the bank angle, the nonlinear pitch model flies with it,
%   and the tilted lift turns the flight path (coordinated turn).
g0 = 9.81;
if isempty(S)
    S = struct('x', fh.trim.x0, 'xl', zeros(4,1), 'psi', 0, 'N', 0, 'E', 0, 'srv', [fh.trim.de; 0; 0], 'thr', fh.trim.thr, ...
               'tf', 0, 'gust', [0 0 0]);
    J = [];
    return
end
% servo outputs -> commands (PWM above 1500 = nose up / roll right / nose right)
cmd = [fh.de_max*min(max((pwm(2) - 1500)/500, -1), 1);
       fh.da_max*min(max((pwm(1) - 1500)/500, -1), 1);
       fh.dr_max*min(max((pwm(4) - 1500)/500, -1), 1)];
thr = min(max((pwm(3) - 1000)/1000, 0), 1);
S.thr = thr;
nsub = max(1, ceil(dt/0.001));  h = dt/nsub;  w0 = zeros(5,1);  vg = 0;  wN = 0;  wE = 0;
windy = nargin >= 6 && ~isempty(W);
if windy, wN = W.wN;  wE = W.wE; end
x = S.x;  xl = S.xl;  srv = S.srv;
for i = 1:nsub
    srv = srv + min(max((cmd - srv)/fh.tau_servo, -fh.servo_rate), fh.servo_rate)*h;      % servos: lag + rate limit
    [A, B] = lat_at(LT, x(1));                         % roll/yaw model at this airspeed
    if windy, [w0, vg] = gust_at(W, S.tf); end         % gusts at this moment of the flight
    u  = srv(2:3);  gb = -A(:,1)*vg/max(x(1), 1);      % a sideways gust acts like a sideslip
    k1 = A*xl + B*u + gb;  k2 = A*(xl + h/2*k1) + B*u + gb;  k3 = A*(xl + h/2*k2) + B*u + gb;  k4 = A*(xl + h*k3) + B*u + gb;
    xl = xl + h/6*(k1 + 2*k2 + 2*k3 + k4);
    xl(4) = min(max(xl(4), -1.4), 1.4);                % (the model is not meant for knife-edge flight)
    bk = [xl(4); xl(2)];
    [k1, aux] = firehawk_eom_wind(x, srv(1), thr, fh, w0, bk);
    k2 = firehawk_eom_wind(x + h/2*k1, srv(1), thr, fh, w0, bk);
    k3 = firehawk_eom_wind(x + h/2*k2, srv(1), thr, fh, w0, bk);
    k4 = firehawk_eom_wind(x + h*k3,   srv(1), thr, fh, w0, bk);
    % heading follows the tilted lift; position follows the heading
    V = max(x(1), 1);  sg = min(max(k1(5)/V, -1), 1);  cg = sqrt(1 - sg^2);
    Lf = 0.5*fh.rho*V^2*fh.aero.S*aux(4);
    chid = (Lf + aux(1)*sin(x(2)))*sin(xl(4))/(fh.mass*V*max(cg, 0.2));
    S.psi = S.psi + chid*h;
    S.N = S.N + ((V*cg + w0(1))*cos(S.psi) + wN)*h;  S.E = S.E + ((V*cg + w0(1))*sin(S.psi) + wE)*h;
    x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    S.tf = S.tf + h;
end
S.gust = [w0(1), w0(2), vg];
S.x = x;  S.xl = xl;  S.srv = srv;
S.psi = mod(S.psi + pi, 2*pi) - pi;

% what the sensors measure
[A, ~] = lat_at(LT, x(1));
bk = [xl(4); xl(2)];
[xd, aux] = firehawk_eom_wind(x, srv(1), thr, fh, w0, bk);
V = max(x(1), 1);  al = x(2);  th = x(4);  phi = xl(4);
sg = min(max(xd(5)/V, -1), 1);  cg = sqrt(1 - sg^2);
qb = 0.5*fh.rho*V^2*fh.aero.S;
Lf = qb*aux(4);
Df = qb*(fh.CD0 + fh.flap*fh.flap_dCD + fh.brake*fh.brake_dCD + fh.aero.k*aux(4)^2);
T  = aux(1);
chid = (Lf + T*sin(al))*sin(phi)/(fh.mass*V*max(cg, 0.2));
% accelerometer: every force except gravity, in the plane's own axes (x forward, z down)
acc = [(T + Lf*sin(al) - Df*cos(al))/fh.mass, 0, -(Lf*cos(al) + Df*sin(al))/fh.mass];
% gyro: body rates that go with how roll, pitch and heading are actually changing
phid = A(4,:)*xl;  thd = xd(4);  psid = chid;
gyro = [phid - psid*sin(th), thd*cos(phi) + psid*cos(th)*sin(phi), -thd*sin(phi) + psid*cos(th)*cos(phi)];
J.imu.gyro       = gyro;
J.imu.accel_body = acc;
J.position       = [S.N, S.E, -x(5)];                  % firehawk_sitl3d adds the start height
J.attitude       = [phi, th, S.psi];
J.velocity       = [(V*cg + w0(1))*cos(S.psi) + wN, (V*cg + w0(1))*sin(S.psi) + wE, -V*sg];   % over the ground
J.airspeed       = V;
end

function [w, vg] = gust_at(W, t)
% Gusts at flight time t: straight line between the gust table's points
G = W.G;  n = numel(G.t);
k = min(floor(t/G.dt) + 1, n - 1);  s = t - (k-1)*G.dt;
w  = [G.Wx(k) + G.Wxd(k)*s; G.Wh(k) + G.Whd(k)*s; G.Wxd(k); G.Whd(k); G.qg(k) + (G.qg(k+1) - G.qg(k))*s/G.dt];
vg = W.vg(k) + (W.vg(k+1) - W.vg(k))*s/G.dt;
end

function [A, B] = lat_at(LT, V)
% Roll/yaw model at airspeed V: straight-line blend between the two nearest table speeds
V = min(max(V, LT.V(1)), LT.V(end));
k = min(floor((V - LT.V(1))/(LT.V(2) - LT.V(1))) + 1, numel(LT.V) - 1);
w = (V - LT.V(k))/(LT.V(k+1) - LT.V(k));
A = (1 - w)*LT.A(:,:,k) + w*LT.A(:,:,k+1);
B = (1 - w)*LT.B(:,:,k) + w*LT.B(:,:,k+1);
end
