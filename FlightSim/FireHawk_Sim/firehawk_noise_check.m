%% firehawk_noise_check.m
% Same flight as firehawk_wind_check in moderate turbulence, but the autopilot flies on
% simulated sensors (firehawk_sensors) through the estimator (firehawk_estimator).
%
% Pitch sources compared:
%   Perfect      true states (must match firehawk_wind_check)
%   Fused        gyro + accelerometer, GPS acceleration removed (what we fly)
%   Fused, no GPS correction
%   Gyro only    drifts with the gyro bias
%   Accel only   throttle and gusts look like pitch
%
% Saves graphs/sensor_noise.png. About 3 minutes.
% LOST = drops 100 m, slows below 8 m/s or pitches past 60 deg.
% OK = alpha 2 deg under stall, airspeed above 1.2 x stall, height within 15 m.
% Noise levels are estimates (fh.sens). The real Pixhawk runs a full EKF and does better.

clear fh M CG R G; firehawk_params;
T = 60;  h_flight = 120;  t_on = 5;  t_meas = 10;  seed = 20261113;  W20 = 30;
M  = struct('name', {'Perfect sensors', 'Fused (gyro + accel)', 'Fused, no GPS correction', 'Gyro only', 'Accel only'}, ...
            'mode', {'perfect', 'fused', 'fused_raw', 'gyro', 'accel'}, ...
            'color', {[0.62 0.62 0.62], [0.10 0.45 0.85], [0.55 0.35 0.75], [0.95 0.55 0.10], [0.85 0.20 0.15]});
h_ok = 15;                                             % [m] "OK" also needs height held within this
CG = struct('name', {sprintf('Target CG (%.0f%% MAC unstable)', -100*fh.SM_target), ...
                     sprintf('Aft CG limit (%.0f%% MAC unstable)', -100*fh.SM_aft)}, ...
            'SM', {fh.SM_target, fh.SM_aft});
a_st = rad2deg(fh.alpha0L + fh.CLmax/fh.aero.CLa);
V_st = sqrt(2*fh.mass*9.81/(fh.rho*fh.aero.S*fh.CLmax));

fprintf('\n=== Sensor noise check: moderate turbulence (%d kt wind), %d s at %d m ===\n', W20, T, h_flight);
fprintf('Sensor noise per sample: gyro %.2f deg/s (bias %.2f deg/s), accelerometer %.2f m/s^2, airspeed %.2f m/s, barometer %.2f m, GPS velocity %.2f m/s\n', ...
        rad2deg(fh.sens.gyro_noise), rad2deg(fh.sens.gyro_bias), fh.sens.accel_noise, fh.sens.V_noise, fh.sens.h_noise, fh.sens.gps_noise);
fprintf('%-30s %-27s | %7s %7s | %7s %7s | %6s %6s | %6s | %7s | %s\n', 'CG', 'Pitch comes from', ...
        'est err', 'est err', 'height', 'height', 'speed', 'speed', 'AoA', 'elev', '');
fprintf('%-30s %-27s | %7s %7s | %7s %7s | %6s %6s | %6s | %7s | %s\n', '', '', ...
        'RMS deg', 'max deg', 'RMS m', 'max m', 'min', 'max', 'max', 'RMS deg', '');
R = struct();
for c = 1:numel(CG)
    f = fh;
    f.x_cg = fh.aero.x_np - CG(c).SM*fh.aero.cbar;
    [f.A_sp, f.B_sp, f.aero] = firehawk_plant(f);
    f.trim = firehawk_trim(f, f.V);
    G = firehawk_gust(f, W20, T, seed, h_flight, t_on);
    for k = 1:numel(M)
        r = fly_noisy(f, G, T, M(k).mode, seed + 1);
        m = r.t >= min(t_meas, max(r.t_end - 2, t_on));    % from 10 s on (earlier if the plane was lost before then)
        r.e_rms = sqrt(mean(r.err(m).^2));   r.e_max = max(abs(r.err(m)));
        r.h_rms = sqrt(mean(r.h(m).^2));     r.h_max = max(abs(r.h(m)));
        r.V_min = min(r.V(m));               r.V_max = max(r.V(m));
        r.a_max = max(r.alpha(m));
        r.de_rms = sqrt(mean((r.de(m) - rad2deg(f.trim.de)).^2));
        r.ok = ~r.lost && r.a_max <= a_st - 2 && r.V_min >= 1.2*V_st && r.h_max <= h_ok;
        if r.lost, verdict = sprintf('LOST at %.0f s', r.t_end); elseif r.ok, verdict = 'OK'; else, verdict = 'CHECK'; end
        fprintf('%-30s %-27s | %7.2f %7.2f | %7.2f %7.2f | %6.2f %6.2f | %6.1f | %7.2f | %s\n', CG(c).name, M(k).name, ...
                r.e_rms, r.e_max, r.h_rms, r.h_max, r.V_min, r.V_max, r.a_max, r.de_rms, verdict);
        if c == 1 && k == 1, R = r; else, R(c,k) = r; end
    end
end
fprintf('(est err = estimated pitch minus true pitch. elev RMS = elevator movement about trim: more movement means more servo wear.)\n');

if exist('OCTAVE_VERSION', 'builtin'), return, end   % (plots below need MATLAB)

%% Figure: the four pitch sources at the aft CG limit
c = 2;
fg = figure('Name', 'Sensor noise', 'Position', [80 60 1000 860]);
tl = tiledlayout(fg, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = [5 4 3 2]
    plot(ax, R(c,k).t, R(c,k).err, 'Color', M(k).color, 'LineWidth', 1.1, 'HandleVisibility', 'off');
end
ylim(ax, [-35 35]);  ylabel(ax, 'Pitch estimate error [deg]');
title(ax, 'How wrong the autopilot is about its pitch angle');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = [5 4 3 2 1]
    plot(ax, R(c,k).t, R(c,k).h, 'Color', M(k).color, 'LineWidth', 1.4, 'DisplayName', M(k).name);
end
ylim(ax, [-90 30]);  ylabel(ax, 'Height error [m]');  title(ax, 'Height: distance from the commanded height');
lgd = legend(ax, 'Orientation', 'horizontal');  lgd.Layout.Tile = 'south';
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = [5 4 3 2 1]
    plot(ax, R(c,k).t, R(c,k).V, 'Color', M(k).color, 'LineWidth', 1.2, 'HandleVisibility', 'off');
end
yline(ax, 1.2*V_st, '--', '1.2 x stall speed', 'HandleVisibility', 'off');
ylim(ax, [8 36]);  ylabel(ax, 'Airspeed [m/s]');  title(ax, 'Airspeed');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for k = [3 2 1]
    plot(ax, R(c,k).t, R(c,k).de, 'Color', M(k).color, 'LineWidth', 0.9, 'HandleVisibility', 'off');
end
ylim(ax, [-12 12]);  ylabel(ax, 'Elevator [deg]');  xlabel(ax, 'Time [s]');
title(ax, 'Elevator: noisy pitch information makes the servo work harder');
title(tl, {'FireHawk on noisy sensors: why the gyro and accelerometer are fused', ...
           sprintf('Nonlinear model, moderate turbulence, %s', CG(c).name)}, 'FontWeight', 'bold');
firehawk_savefig(fg, 'sensor_noise');
fprintf('\nSaved to graphs/: sensor_noise.png (+ PDF copy)\n');

%% Local functions
function r = fly_noisy(f, G, T, mode, seed)
% Same flight as firehawk_wind_check (nonlinear airframe + wind at 1 ms RK4, autopilot at 50 Hz
% with one-sample delay, energy controller, X20MG-class servo), but the autopilot works from
% the estimator's states unless mode is 'perfect'.
dt = 0.001;  n = round(T/dt);  k_ctrl = round(f.Ts/dt);  ns = ceil(n/k_ctrl);
db = deg2rad(0.1);  slop = deg2rad(0.15);  tau = f.tau_servo;
x = f.trim.x0;  de0 = f.trim.de;
u_cmd = de0;  u_next = de0;  arm = de0;  surf = de0;  integ = 0;  thr = f.trim.thr;
ilim = f.int_lim/max(f.Ki, eps);
N7 = reshape(firehawk_randn(7*ns, seed), ns, 7);       % sensor noise, the same for every mode
est = firehawk_estimator([], [], f, mode);
nl = floor(n/10);
r = struct('t', zeros(nl,1), 'h', zeros(nl,1), 'V', zeros(nl,1), 'alpha', zeros(nl,1), ...
           'de', zeros(nl,1), 'err', zeros(nl,1), 'lost', false, 't_end', T);
clear firehawk_tecs
j = 0;  is = 0;  e_est = 0;
for i = 1:n
    t = (i-1)*dt;
    kg = min(floor(t/G.dt) + 1, numel(G.t) - 1);  s = t - G.t(kg);
    wind = [G.Wx(kg) + G.Wxd(kg)*s; G.Wh(kg) + G.Whd(kg)*s; G.Wxd(kg); G.Whd(kg); ...
            G.qg(kg) + (G.qg(kg+1) - G.qg(kg))*s/G.dt];
    if mod(i-1, k_ctrl) == 0                           % autopilot step (50 Hz)
        is = is + 1;
        u_cmd = u_next;
        if strcmp(mode, 'perfect')
            xm = x;
        else
            xd  = firehawk_eom_wind(x, surf, thr, f, wind);
            m   = firehawk_sensors(x, xd, wind, f, N7(is,:));
            [est, xm] = firehawk_estimator(est, m, f, mode);
        end
        e_est = xm(4) - x(4);                          % estimate minus truth, at this sample
        [th_ref, thr_c] = firehawk_tecs(0, f.V, xm, f);
        thr = min(max(thr_c, 0), 1);
        e = th_ref - xm(4);
        integ = min(max(integ + e*f.Ts, -ilim), ilim);
        u = de0 + firehawk_gain_scale(xm(1), f)*(f.Kp*e + f.Ki*integ - f.Kq*xm(3));
        u_next = min(max(u, -f.de_max), f.de_max);
    end
    err = u_cmd - arm;
    if abs(err) > db/2
        arm = arm + min(max((err - sign(err)*db/2)/tau, -f.servo_rate), f.servo_rate)*dt;
    end
    if arm - surf > slop/2, surf = arm - slop/2; elseif surf - arm > slop/2, surf = arm + slop/2; end
    k1 = firehawk_eom_wind(x,           surf, thr, f, wind);
    k2 = firehawk_eom_wind(x + dt/2*k1, surf, thr, f, wind);
    k3 = firehawk_eom_wind(x + dt/2*k2, surf, thr, f, wind);
    k4 = firehawk_eom_wind(x + dt*k3,   surf, thr, f, wind);
    x  = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    if mod(i, 10) == 0
        j = j + 1;
        r.t(j) = t + dt;  r.h(j) = x(5);  r.V(j) = x(1);  r.alpha(j) = rad2deg(x(2));
        r.de(j) = rad2deg(surf);  r.err(j) = rad2deg(e_est);
    end
    if x(5) < -100 || x(1) < 8 || abs(x(4)) > deg2rad(60)   % lost control: stop here
        r.lost = true;  r.t_end = t;
        r.t = r.t(1:j);  r.h = r.h(1:j);  r.V = r.V(1:j);  r.alpha = r.alpha(1:j);  r.de = r.de(1:j);  r.err = r.err(1:j);
        return
    end
end
end
