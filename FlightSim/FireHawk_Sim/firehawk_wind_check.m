%% firehawk_wind_check.m
% Nonlinear model in Dryden turbulence (firehawk_gust) with the full autopilot:
% TECS holding height and 18 m/s, pitch loop at 50 Hz with one-sample delay, X20MG-class servo.
% Light, moderate and severe turbulence (MIL-F-8785C) at the target CG and the aft limit.
% Same seed every run, so only the gust strength changes.
%
% 60 s at 120 m. Still air for 5 s, then turbulence fades in. Measured from 10 s on.
% Saves graphs/wind_gusts.png. 1-2 minutes.
%
% OK = alpha at least 2 deg below stall, airspeed above 1.2 x stall,
%      elevator on its limit less than 1% of the time.
% Pitch plane only, perfect sensors.

clear fh L CG R G Gs; firehawk_params;
T = 60;  h_flight = 120;  t_on = 5;  t_meas = 10;  seed = 20261113;
L  = struct('name', {'Light', 'Moderate', 'Severe'}, 'W20', {15, 30, 45}, ...
            'color', {[0.20 0.60 0.30], [0.95 0.55 0.10], [0.85 0.20 0.15]});
CG = struct('name', {sprintf('Target CG (%.0f%% MAC unstable)', -100*fh.SM_target), ...
                     sprintf('Aft CG limit (%.0f%% MAC unstable)', -100*fh.SM_aft)}, ...
            'SM', {fh.SM_target, fh.SM_aft});
a_st = rad2deg(fh.alpha0L + fh.CLmax/fh.aero.CLa);                      % stall angle [deg]
V_st = sqrt(2*fh.mass*9.81/(fh.rho*fh.aero.S*fh.CLmax));                % stall speed [m/s]

fprintf('\n=== Turbulence check: nonlinear model, full autopilot, %d s at %d m ===\n', T, h_flight);
fprintf('Stall angle %.1f deg, stall speed %.1f m/s. Wind speeds are at 6 m above the ground.\n', a_st, V_st);
fprintf('%-30s %-17s %6s %6s | %7s %7s | %6s %6s | %6s | %7s %6s | %7s | %s\n', 'CG', 'Level', 'gust', 'gust', ...
        'height', 'height', 'speed', 'speed', 'AoA', 'elev', 'elev', 'thr', '');
fprintf('%-30s %-17s %6s %6s | %7s %7s | %6s %6s | %6s | %7s %6s | %7s | %s\n', '', '(wind)', 'fwd', 'vert', ...
        'RMS', 'max', 'min', 'max', 'max', 'RMS', 'limit', 'range', '');
fprintf('%-30s %-17s %6s %6s | %7s %7s | %6s %6s | %6s | %7s %6s | %7s | %s\n', '', '', 'm/s', 'm/s', ...
        'm', 'm', 'm/s', 'm/s', 'deg', 'deg', '%time', '%', '');
R = struct();
for c = 1:numel(CG)
    f = fh;
    f.x_cg = fh.aero.x_np - CG(c).SM*fh.aero.cbar;                      % move the CG
    [f.A_sp, f.B_sp, f.aero] = firehawk_plant(f);
    f.trim = firehawk_trim(f, f.V);
    for k = 1:numel(L)
        G = firehawk_gust(f, L(k).W20, T, seed, h_flight, t_on);
        r = fly_gusts(f, G, T);
        m = r.t >= t_meas;
        r.h_rms = sqrt(mean(r.h(m).^2));     r.h_max = max(abs(r.h(m)));
        r.V_min = min(r.V(m));               r.V_max = max(r.V(m));
        r.a_max = max(r.alpha(m));
        r.de_rms = sqrt(mean((r.de(m) - rad2deg(f.trim.de)).^2));
        r.sat = 100*mean(abs(r.cmd(m)) >= rad2deg(f.de_max) - 1e-9);
        r.thr_min = 100*min(r.thr(m));       r.thr_max = 100*max(r.thr(m));
        r.gu = sqrt(mean(G.Wx(G.t >= t_meas).^2));  r.gw = sqrt(mean(G.Wh(G.t >= t_meas).^2));
        r.ok = r.a_max <= a_st - 2 && r.V_min >= 1.2*V_st && r.sat < 1;
        fprintf('%-30s %-17s %6.2f %6.2f | %7.2f %7.2f | %6.2f %6.2f | %6.1f | %7.2f %6.1f | %3.0f-%3.0f | %s\n', ...
                CG(c).name, sprintf('%s (%d kt)', L(k).name, L(k).W20), r.gu, r.gw, r.h_rms, r.h_max, ...
                r.V_min, r.V_max, r.a_max, r.de_rms, r.sat, r.thr_min, r.thr_max, okstr(r.ok));
        if c == 1 && k == 1, R = r; else, R(c,k) = r; end
        if c == 1, Gs(k) = G; end                                       %#ok<SAGROW>
    end
end
fprintf('(height = distance from the commanded height. AoA max must stay under %.1f deg. elev RMS = elevator movement about trim.)\n', a_st - 2);

if exist('OCTAVE_VERSION', 'builtin'), return, end   % (plots below need MATLAB)

%% Figure: the three turbulence levels at the aft CG limit (the harder case)
c = 2;
fg = figure('Name', 'Turbulence', 'Position', [80 60 1000 900]);
tl = tiledlayout(fg, 5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = numel(L):-1:1
    plot(ax, Gs(k).t, Gs(k).Wh, 'Color', L(k).color, 'LineWidth', 1.0, 'HandleVisibility', 'off');
end
ylabel(ax, 'Vertical gust [m/s]');  title(ax, 'The turbulence: up and down air movement, Dryden model (MIL-F-8785C). Same shape, three strengths');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = numel(L):-1:1
    plot(ax, R(c,k).t, R(c,k).h, 'Color', L(k).color, 'LineWidth', 1.3, ...
         'DisplayName', sprintf('%s turbulence (%d kt wind)', L(k).name, L(k).W20));
end
ylabel(ax, 'Height error [m]');  title(ax, 'Height: distance from the commanded height');
lgd = legend(ax, 'Orientation', 'horizontal');  lgd.Layout.Tile = 'south';
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = numel(L):-1:1
    plot(ax, R(c,k).t, R(c,k).V, 'Color', L(k).color, 'LineWidth', 1.3, 'HandleVisibility', 'off');
end
yline(ax, 1.2*V_st, '--', '1.2 x stall speed', 'HandleVisibility', 'off');
ylabel(ax, 'Airspeed [m/s]');  title(ax, 'Airspeed');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = numel(L):-1:1
    plot(ax, R(c,k).t, R(c,k).alpha, 'Color', L(k).color, 'LineWidth', 1.0, 'HandleVisibility', 'off');
end
yline(ax, a_st, '--', 'Stall angle', 'HandleVisibility', 'off');
ylim(ax, [-10 13]);                                 % room to see the stall line and its label
ylabel(ax, 'Angle of attack [deg]');  title(ax, 'Angle of attack (gusts push it toward stall)');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = numel(L):-1:1
    plot(ax, R(c,k).t, R(c,k).de, 'Color', L(k).color, 'LineWidth', 1.0, 'HandleVisibility', 'off');
end
ylabel(ax, 'Elevator [deg]');  xlabel(ax, 'Time [s]');
title(ax, sprintf('Elevator (travel limit is +/-%.0f deg)', rad2deg(fh.de_max)));
title(tl, {'FireHawk in turbulence: holding height and airspeed', ...
           sprintf('Nonlinear model, full autopilot, %s, %d m above ground', CG(c).name, h_flight)}, ...
      'FontWeight', 'bold');
firehawk_savefig(fg, 'wind_gusts');
fprintf('\nSaved to graphs/: wind_gusts.png (+ PDF copy)\n');

%% Local functions
function r = fly_gusts(f, G, T)
% One flight: nonlinear airframe + wind at 1 ms (RK4), autopilot at 50 Hz with one-sample
% delay, energy controller on top, X20MG-class servo with deadband, lag, rate limit and slop.
dt = 0.001;  n = round(T/dt);  k_ctrl = round(f.Ts/dt);
db = deg2rad(0.1);  slop = deg2rad(0.15);  tau = f.tau_servo;
x = f.trim.x0;  de0 = f.trim.de;
u_cmd = de0;  u_next = de0;  arm = de0;  surf = de0;  integ = 0;  thr = f.trim.thr;  th_ref = f.trim.theta;
ilim = f.int_lim/max(f.Ki, eps);
nl = floor(n/10);
r = struct('t', zeros(nl,1), 'h', zeros(nl,1), 'V', zeros(nl,1), 'alpha', zeros(nl,1), ...
           'de', zeros(nl,1), 'cmd', zeros(nl,1), 'thr', zeros(nl,1), 'theta', zeros(nl,1));
clear firehawk_tecs                                    % start the energy controller fresh
j = 0;
for i = 1:n
    t = (i-1)*dt;
    if mod(i-1, k_ctrl) == 0                           % autopilot step (50 Hz)
        u_cmd = u_next;                                % last step's command arrives now
        [th_ref, thr_c] = firehawk_tecs(0, f.V, x, f); % hold height 0 and cruise speed
        thr = min(max(thr_c, 0), 1);
        e = th_ref - x(4);
        integ = min(max(integ + e*f.Ts, -ilim), ilim);
        u = de0 + firehawk_gain_scale(x(1), f)*(f.Kp*e + f.Ki*integ - f.Kq*x(3));
        u_next = min(max(u, -f.de_max), f.de_max);
    end
    err = u_cmd - arm;                                 % servo: deadband, lag, rate limit
    if abs(err) > db/2
        arm = arm + min(max((err - sign(err)*db/2)/tau, -f.servo_rate), f.servo_rate)*dt;
    end
    if arm - surf > slop/2, surf = arm - slop/2; elseif surf - arm > slop/2, surf = arm + slop/2; end
    kg = min(floor(t/G.dt) + 1, numel(G.t) - 1);  s = t - G.t(kg);      % wind now (straight line between table points)
    wind = [G.Wx(kg) + G.Wxd(kg)*s; G.Wh(kg) + G.Whd(kg)*s; G.Wxd(kg); G.Whd(kg); ...
            G.qg(kg) + (G.qg(kg+1) - G.qg(kg))*s/G.dt];
    k1 = firehawk_eom_wind(x,           surf, thr, f, wind);
    k2 = firehawk_eom_wind(x + dt/2*k1, surf, thr, f, wind);
    k3 = firehawk_eom_wind(x + dt/2*k2, surf, thr, f, wind);
    k4 = firehawk_eom_wind(x + dt*k3,   surf, thr, f, wind);
    x  = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    if mod(i, 10) == 0
        j = j + 1;
        r.t(j) = t + dt;  r.h(j) = x(5);  r.V(j) = x(1);  r.alpha(j) = rad2deg(x(2));
        r.de(j) = rad2deg(surf);  r.cmd(j) = rad2deg(u_next);  r.thr(j) = thr;  r.theta(j) = rad2deg(x(4));
    end
end
end

function s = okstr(b)
if b, s = 'OK'; else, s = 'CHECK'; end
end
