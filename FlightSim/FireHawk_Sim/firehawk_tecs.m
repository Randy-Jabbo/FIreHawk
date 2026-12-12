function [theta_cmd, thr_cmd, info] = firehawk_tecs(h_dem, V_dem, x, fh)
%FIREHAWK_TECS  Simplified total energy control (same idea as ArduPlane's TECS).
%   [theta_cmd, thr_cmd, info] = firehawk_tecs(h_dem, V_dem, x, fh)
%
%   Throttle controls total energy   E = g*h + V^2/2
%   Pitch controls the balance       B = g*h - V^2/2
%
%   Limits: airspeed demand clamped to [Vmin, Vmax], height demand rate-limited to the
%   climb/sink rates, pitch demand limited and rate-limited.
%   Underspeed: below Vmin at full throttle, pitch gives up height and holds speed only.
%
%   h_dem [m], V_dem [m/s], x = 7 airframe states (firehawk_eom)
%   theta_cmd [rad], thr_cmd [0..1]
%   info = [filtered h_dem; filtered V_dem; underspeed flag; E_err; B_err]
%
%   Runs every fh.Ts. Persistent variables hold its state between steps.

persistent hf Vf iE iB Vp Vd us th_c thr_raw

T  = fh.tecs;
Ts = fh.Ts;
g  = 9.81;
V  = x(1);  al = x(2);  th = x(4);  h = x(5);

if isempty(hf)                 % first call: start from where the plane is
    hf = h;  Vf = V;  iE = 0;  iB = 0;  Vp = V;  Vd = 0;  us = 0;
    th_c = fh.trim.theta;  thr_raw = fh.trim.thr;
end

%% 1. Shape the demands (limits on what we ask for)
Vc  = min(max(V_dem, T.Vmin), T.Vmax);
hfp = hf;  Vfp = Vf;
hf  = hf + min(max(h_dem - hf, -T.sink*Ts), T.climb*Ts);
Vf  = Vf + min(max(Vc - Vf, -T.acc*Ts), T.acc*Ts);
hdd = (hf - hfp)/Ts;           % demanded climb rate
Vdd = (Vf - Vfp)/Ts;           % demanded acceleration

%% 2. Measured rates (an EKF provides these in ArduPlane)
hd = V*sin(th - al);                           % climb rate
Vd = Vd + ((V - Vp)/Ts - Vd)*Ts/T.lpf;  Vp = V; % filtered acceleration

%% 3. Underspeed protection (latched)
if us == 0 && V < T.Vmin - 0.5 && thr_raw >= 0.95
    us = 1;
end
if us == 1 && V > T.Vmin + 1.0 && thr_raw < 0.9
    us = 0;
end
if us == 1
    hf = h;  hdd = 0;  iB = min(iB, 0);        % forget the height target for now
end
wK = 1 + us;  wP = 2 - wK;                     % weights: normal 1/1, underspeed speed-only

%% 4. Throttle: total energy
E_err  = g*(hf - h) + 0.5*(Vf^2 - V^2);
Ed_dem = g*hdd + Vf*Vdd;
Ed     = g*hd + V*Vd;
Edc    = Ed_dem + E_err/T.tauE;               % energy rate we want right now
thr_raw = fh.trim.thr + T.kE*Edc + T.KtD*(Edc - Ed) + iE;
thr_cmd = min(max(thr_raw, 0), 1);
if ~((thr_raw > 1 && E_err > 0) || (thr_raw < 0 && E_err < 0))     % anti-windup
    iE = min(max(iE + T.KtI*E_err*Ts, -T.iEmax), T.iEmax);
end

%% 5. Pitch: energy balance
B_err  = wP*g*(hf - h) - wK*0.5*(Vf^2 - V^2);
Bd_dem = wP*g*hdd - wK*Vf*Vdd;
Bd     = wP*g*hd  - wK*V*Vd;
Bdc    = Bd_dem + B_err/T.tauB;
raw    = fh.trim.theta + (0.5*Bdc + T.KbD*(Bdc - Bd))/(g*V) + iB;
th_new = min(max(raw, T.thmin), T.thmax);
th_c   = th_c + min(max(th_new - th_c, -T.thrate*Ts), T.thrate*Ts);
if ~((raw > T.thmax && B_err > 0) || (raw < T.thmin && B_err < 0)) % anti-windup
    iB = min(max(iB + T.KbI*B_err/(g*V)*Ts, -T.iBmax), T.iBmax);
end

theta_cmd = th_c;
info = [hf; Vf; us; E_err; B_err];
end
