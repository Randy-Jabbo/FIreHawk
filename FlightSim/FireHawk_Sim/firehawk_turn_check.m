%% firehawk_turn_check.m
% Pitch and roll together: turns at the unstable CG.
%   1. Steady turns: g load, alpha, stall margin, elevator, throttle
%   2. Pitch-loop margins in turns and on the landing approaches
%   3. Flown turns: roll in, hold 20 s, roll out, TECS holding height and speed,
%      with and without turn compensation
%
% The roll/yaw model (firehawk_lat_plant + roll autopilot) gives the bank angle and the
% nonlinear pitch model (firehawk_eom_wind) flies it.
% Turn compensation: a steady turn needs a constant body pitch rate (12.5 deg/s at 35 deg
% bank). The pitch loop is told that rate so it does not damp it out. ArduPlane does the same.
%
% Saves graphs/turns.png. About 2 minutes.
% Assumes a coordinated turn, a linear roll/yaw model on estimated geometry, perfect sensors.

clear fh CG B R; firehawk_params;
g0 = 9.81;  a = fh.aero;
CG = struct('name', {sprintf('Target CG (%.0f%% MAC unstable)', -100*fh.SM_target), ...
                     sprintf('Aft CG limit (%.0f%% MAC unstable)', -100*fh.SM_aft)}, ...
            'SM', {fh.SM_target, fh.SM_aft});
cgs = {'Target', 'Aft limit'};
a_st = fh.alpha0L + fh.CLmax/a.CLa;
V_st = sqrt(2*fh.mass*g0/(fh.rho*a.S*fh.CLmax));

%% 1. Steady turns
fprintf('\n=== 1. Steady level turns at %.0f m/s (aft CG limit) ===\n', fh.V);
fprintf('%6s | %6s | %7s | %8s %8s | %8s %8s | %11s | %10s\n', 'Bank', 'g load', 'Radius', 'Angle of', 'Margin', 'Elevator', 'Throttle', 'Stall speed', 'Pitch rate');
fprintf('%6s | %6s | %7s | %8s %8s | %8s %8s | %11s | %10s\n', 'deg', '', 'm', 'attack', 'to stall', 'deg', '%', 'in turn m/s', 'deg/s');
f = at_cg(fh, CG(2).SM);
for b = [0 20 30 35 45 60]
    tr = firehawk_turn_trim(f, fh.V, deg2rad(b));
    if b == 0, rad = Inf; else, rad = fh.V^2/(g0*tand(b)); end
    fprintf('%6.0f | %6.2f | %7.0f | %8.1f %8.1f | %8.1f %8.0f | %11.1f | %10.1f\n', b, tr.n, rad, rad2deg(tr.alpha), rad2deg(a_st - tr.alpha), ...
            rad2deg(tr.de), 100*tr.thr, V_st*sqrt(tr.n), rad2deg(tr.q));
end
fprintf('(Pitch rate = how fast the nose must keep pitching, in the plane''s own axes, just to hold the turn. Bank limit is %.0f deg.)\n', rad2deg(fh.phi_max));

%% 2. Pitch-loop margins in turns and on landing approaches
fprintf('\n=== 2. Pitch-loop stability margins away from straight-and-level cruise (need PM >= %d deg, GM >= %d dB) ===\n', fh.PM_req, fh.GM_req);
fprintf('%-10s %-34s | %7s %9s %9s | %s\n', 'CG', 'Condition', 'PM deg', 'GMlow dB', 'GMhigh dB', 'Verdict');
worst = Inf;
for c = 1:2
    f = at_cg(fh, CG(c).SM);
    for V = [13 18]
        for b = [0 30 35 45]
            r = firehawk_pitch_margins(f, V, deg2rad(b));
            worst = min(worst, r.PM);
            fprintf('%-10s %-34s | %7.1f %9.1f %9.1f | %s\n', cgs{c}, sprintf('%2.0f m/s, %2.0f deg bank (%.2f g)', V, b, r.trim.n), ...
                    r.PM, r.GM_dn, r.GM_up, okstr(r.maxpole < 1 && r.PM >= fh.PM_req && r.GM_up >= fh.GM_req && -r.GM_dn >= fh.GM_req));
        end
    end
    nm = {'clean', 'flaps', 'airbrakes', 'flaps + airbrakes'};  fl = [0 1 0 1];  br = [0 0 1 1];
    for i = 1:4
        f2 = f;  f2.flap = fl(i);  f2.brake = br(i);
        Vs = sqrt(2*fh.mass*g0/(fh.rho*a.S*(fh.CLmax + fl(i)*fh.flap_dCLmax + br(i)*fh.brake_dCLmax)));
        for m = [1.2 1.3]
            r = firehawk_pitch_margins(f2, m*Vs, 0);
            worst = min(worst, r.PM);
            fprintf('%-10s %-34s | %7.1f %9.1f %9.1f | %s\n', cgs{c}, sprintf('landing, %s, %.1f m/s', nm{i}, m*Vs), ...
                    r.PM, r.GM_dn, r.GM_up, okstr(r.maxpole < 1 && r.PM >= fh.PM_req && r.GM_up >= fh.GM_req && -r.GM_dn >= fh.GM_req));
        end
    end
end
fprintf('Worst phase margin in this table: %.1f deg. (GMlow = how far the gain can FALL before the unstable plane gets away.)\n', worst);
fprintf('The wings-level rows repeat firehawk_tecs_check (no toolbox needed here).\n');

%% 3. Flown turns on the combined model
T = 35;  t_in = 5;  t_out = 25;
B = struct('bank', {30, 35, 45, 35}, 'W20', {0, 0, 0, 30}, ...
           'name', {'30 deg', '35 deg (bank limit)', '45 deg (past limit)', '35 deg + moderate turb.'});
fprintf('\n=== 3. Flown turns at %.0f m/s: roll in at %d s, hold, roll out at %d s. Energy controller holds height and speed ===\n', fh.V, t_in, t_out);
fprintf('%-10s %-24s %-12s | %7s %7s | %6s %6s | %6s %8s | %8s %8s | %s\n', 'CG', 'Turn', 'Turn', 'height', 'height', 'speed', 'speed', ...
        'AoA', 'margin', 'elevator', 'throttle', '');
fprintf('%-10s %-24s %-12s | %7s %7s | %6s %6s | %6s %8s | %8s %8s | %s\n', '', '', 'compensation', 'lost m', 'gain m', 'min', 'max', ...
        'max', 'to stall', 'max deg', 'max %', '');
R = struct();
for c = 1:2
    f = at_cg(fh, CG(c).SM);
    for k = 1:numel(B)
        for comp = [0 1]
            f.turn_comp = comp;
            r = fly_turn(f, T, t_in, t_out, deg2rad(B(k).bank), B(k).W20, 20261116);
            m = r.t >= t_in;
            r.lost = -min(r.h(m));  r.gain = max(r.h(m));  r.V_min = min(r.V(m));  r.V_max = max(r.V(m));
            r.a_max = max(r.alpha(m));  r.de_max = max(abs(r.de(m)));  r.thr_max = 100*max(r.thr(m));
            r.ok = ~r.bad && rad2deg(a_st) - r.a_max >= 2 && r.V_min >= 1.2*V_st*sqrt(1/cosd(B(k).bank)) && r.lost <= 10;
            if r.bad, verdict = 'LOST CONTROL'; elseif r.ok, verdict = 'OK'; else, verdict = 'CHECK'; end
            if comp, cn = 'on'; else, cn = 'off'; end
            fprintf('%-10s %-24s %-12s | %7.1f %7.1f | %6.1f %6.1f | %6.1f %8.1f | %8.1f %8.0f | %s\n', cgs{c}, B(k).name, cn, ...
                    r.lost, r.gain, r.V_min, r.V_max, r.a_max, rad2deg(a_st) - r.a_max, r.de_max, r.thr_max, verdict);
            if c == 1 && k == 1 && comp == 0, R = r; else, R(c,k,comp+1) = r; end
        end
    end
end
fprintf('(OK = stays 2 deg or more below stall, airspeed above 1.2 x the stall speed in that turn, and loses no more than 10 m.\n');
fprintf(' height lost / gain = furthest below / above the commanded height from the roll-in on.)\n');

if exist('OCTAVE_VERSION', 'builtin'), return, end   % (plots below need MATLAB)

%% Figure: the 35 deg turn at the aft CG limit, with and without turn compensation
c = 2;  k = 2;
fg = figure('Name', 'Turns', 'Position', [80 60 1000 860]);
tl = tiledlayout(fg, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
col = {[0.85 0.20 0.15], [0.10 0.45 0.85]};  nm = {'No turn compensation', 'With turn compensation'};
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, R(c,k,2).t, R(c,k,2).phi, 'Color', [0.3 0.3 0.3], 'LineWidth', 1.6, 'HandleVisibility', 'off');
ylabel(ax, 'Bank angle [deg]');  title(ax, 'Bank angle (from the roll autopilot)');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for j = 1:2
    plot(ax, R(c,k,j).t, R(c,k,j).h, 'Color', col{j}, 'LineWidth', 1.6, 'DisplayName', nm{j});
end
ylabel(ax, 'Height error [m]');  title(ax, 'Height: distance from the commanded height');
lgd = legend(ax, 'Orientation', 'horizontal');  lgd.Layout.Tile = 'south';
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for j = 1:2
    plot(ax, R(c,k,j).t, R(c,k,j).alpha, 'Color', col{j}, 'LineWidth', 1.4, 'HandleVisibility', 'off');
end
yline(ax, rad2deg(a_st), '--', 'Stall angle', 'HandleVisibility', 'off');
ylim(ax, [-2 12]);  ylabel(ax, 'Angle of attack [deg]');  title(ax, 'Angle of attack (the turn needs more lift)');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for j = 1:2
    plot(ax, R(c,k,j).t, R(c,k,j).de, 'Color', col{j}, 'LineWidth', 1.2, 'HandleVisibility', 'off');
end
ylabel(ax, 'Elevator [deg]');  xlabel(ax, 'Time [s]');  title(ax, 'Elevator');
title(tl, {sprintf('FireHawk in a %d deg banked turn: pitch and roll together', B(k).bank), ...
           sprintf('Combined model at %.0f m/s, %s. Roll/yaw geometry is estimated', fh.V, CG(c).name)}, 'FontWeight', 'bold');
firehawk_savefig(fg, 'turns');
fprintf('\nSaved to graphs/: turns.png (+ PDF copy)\n');

%% Local functions
function f = at_cg(fh, SM)
f = fh;
f.x_cg = fh.aero.x_np - SM*fh.aero.cbar;
[f.A_sp, f.B_sp, f.aero] = firehawk_plant(f);
f.trim = firehawk_trim(f, f.V);
[f.A_lat, f.B_lat, f.lat] = firehawk_lat_plant(f);
end

function r = fly_turn(f, T, t_in, t_out, bank, W20, seed)
% Combined flight. Pitch: nonlinear model with bank input, at 1 ms (RK4). Roll/yaw: the linear
% model with the roll autopilot and yaw damper. Autopilot at 50 Hz with one-sample delay.
% Energy controller holds height 0 and cruise speed. X20MG-class elevator servo.
dt = 0.001;  n = round(T/dt);  kc = round(f.Ts/dt);
db = deg2rad(0.1);  slop = deg2rad(0.15);  tau = f.tau_servo;
x = f.trim.x0;  de0 = f.trim.de;
u_cmd = de0;  u_next = de0;  arm = de0;  surf = de0;  integ = 0;  thr = f.trim.thr;
ilim = f.int_lim/max(f.Ki, eps);
xl = zeros(4,1);  srv = [0; 0];  l_cmd = [0; 0];  l_next = [0; 0];  rw = 0;  r_prev = 0;   % roll/yaw: [beta p r phi]
al = f.tau_wash/(f.tau_wash + f.Ts);  lim = [f.da_max; f.dr_max];
if W20 > 0, G = firehawk_gust(f, W20, T, seed, 120, t_in - 3); else, G = []; end
nl = floor(n/10);
r = struct('t', zeros(nl,1), 'h', zeros(nl,1), 'V', zeros(nl,1), 'alpha', zeros(nl,1), 'de', zeros(nl,1), ...
           'thr', zeros(nl,1), 'phi', zeros(nl,1), 'theta', zeros(nl,1), 'bad', false);
clear firehawk_tecs
j = 0;
for i = 1:n
    t = (i-1)*dt;
    if isempty(G)
        wind = zeros(5,1);
    else
        kg = min(floor(t/G.dt) + 1, numel(G.t) - 1);  s = t - G.t(kg);
        wind = [G.Wx(kg) + G.Wxd(kg)*s; G.Wh(kg) + G.Whd(kg)*s; G.Wxd(kg); G.Whd(kg); G.qg(kg) + (G.qg(kg+1) - G.qg(kg))*s/G.dt];
    end
    phi = min(max(xl(4), -1.4), 1.4);  bk = [phi; xl(2)];
    if mod(i-1, kc) == 0                               % autopilot step (50 Hz)
        u_cmd = u_next;  l_cmd = l_next;
        sc = firehawk_gain_scale(x(1), f);
        % roll autopilot + yaw damper
        ref = bank*(t >= t_in && t < t_out);
        rw = al*(rw + xl(3) - r_prev);  r_prev = xl(3);
        l_next = min(max([sc*(f.Kphi*(ref - xl(4)) - f.Kp_roll*xl(2)); -sc*f.Kr_yaw*rw], -lim), lim);
        % energy controller (needs the true climb rate, which is not V*sin(theta - alpha) when banked)
        xd  = firehawk_eom_wind(x, surf, thr, f, wind, bk);
        xm  = x;  xm(2) = x(4) - asin(min(max(xd(5)/max(x(1), 1), -1), 1));
        [th_ref, thr_c] = firehawk_tecs(0, f.V, xm, f);
        thr = min(max(thr_c, 0), 1);
        % pitch loop, with or without turn compensation
        q_turn = f.turn_comp*g_turn(phi, x(4), x(1));  % pitch rate the turn itself needs
        e = th_ref - x(4);
        integ = min(max(integ + e*f.Ts, -ilim), ilim);
        u = de0 + sc*(f.Kp*e + f.Ki*integ - f.Kq*(x(3) - q_turn));
        u_next = min(max(u, -f.de_max), f.de_max);
    end
    err = u_cmd - arm;                                 % elevator servo: deadband, lag, rate limit, slop
    if abs(err) > db/2
        arm = arm + min(max((err - sign(err)*db/2)/tau, -f.servo_rate), f.servo_rate)*dt;
    end
    if arm - surf > slop/2, surf = arm - slop/2; elseif surf - arm > slop/2, surf = arm + slop/2; end
    srv = srv + min(max((l_cmd - srv)/tau, -f.servo_rate), f.servo_rate)*dt;      % aileron and rudder servos
    k1 = f.A_lat*xl + f.B_lat*srv;  k2 = f.A_lat*(xl + dt/2*k1) + f.B_lat*srv;
    k3 = f.A_lat*(xl + dt/2*k2) + f.B_lat*srv;  k4 = f.A_lat*(xl + dt*k3) + f.B_lat*srv;
    xl = xl + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    k1 = firehawk_eom_wind(x,           surf, thr, f, wind, bk);
    k2 = firehawk_eom_wind(x + dt/2*k1, surf, thr, f, wind, bk);
    k3 = firehawk_eom_wind(x + dt/2*k2, surf, thr, f, wind, bk);
    k4 = firehawk_eom_wind(x + dt*k3,   surf, thr, f, wind, bk);
    x  = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    if mod(i, 10) == 0
        j = j + 1;
        r.t(j) = t + dt;  r.h(j) = x(5);  r.V(j) = x(1);  r.alpha(j) = rad2deg(x(2));  r.de(j) = rad2deg(surf);
        r.thr(j) = thr;  r.phi(j) = rad2deg(xl(4));  r.theta(j) = rad2deg(x(4));
    end
    if abs(x(4)) > deg2rad(60) || x(1) < 6 || x(5) < -100          % lost control: stop here
        r.bad = true;
        r.t = r.t(1:j);  r.h = r.h(1:j);  r.V = r.V(1:j);  r.alpha = r.alpha(1:j);  r.de = r.de(1:j);
        r.thr = r.thr(1:j);  r.phi = r.phi(1:j);  r.theta = r.theta(1:j);
        return
    end
end
end

function q = g_turn(phi, theta, V)
% Body pitch rate of a steady coordinated turn at bank phi [rad/s]
q = 9.81*sin(phi)*tan(phi)*cos(theta)/max(V, 1);
end

function s = okstr(b)
if b, s = 'OK'; else, s = 'CHECK'; end
end
