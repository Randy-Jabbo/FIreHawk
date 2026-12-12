%% firehawk_launch_check.m
% Hand launch on the nonlinear model with the normal pitch controller.
%   - released 2 m up, thrown 5 deg up, nose 5 deg above the throw
%   - autopilot holds a takeoff pitch angle (like ArduPlane TAKEOFF)
%   - full throttle, either running at release or starting 0.25 s later (TKOFF_THR_DELAY)
% A launch fails if the plane sinks below h_min (1 m) in the first 6 s.
%
% Finds the slowest throw that works for each setup and plots throws at a few speeds.
% 1-2 minutes.
%
% The result depends on post-stall lift, the least certain part of the airfoil model.
% The 14x10 folding prop is a rough estimate scaled from the 12x8E data.

clear fh C; firehawk_params;
h0 = 2.0;       % [m] release height
T  = 6;         % [s] simulated after release
fh.launch_hmin = 1.0;   % [m] a launch fails if the plane sinks below this height

%% Setups to compare
base = fh;
p14 = fh;  p14.prop_D_in = 14;  p14.prop_CT = 1.08*fh.prop_CT;  p14.prop_CP = 1.20*fh.prop_CP;
hot = fh;  hot.rho = 89875/(287.05*(35 + 273.15));           % 1.016 kg/m^3: 35 C at 1000 m (pressure 89.9 kPa)
C = struct('name', {'12x8E', '14x10F folding (rough)', '12x8E, hot day (35 C, 1000 m)'}, ...
           'f', {base, p14, hot});

fprintf('\n=== Slowest hand throw that still flies away (release %.0f m up, never below %.0f m) ===\n', h0, fh.launch_hmin);
fprintf('%-32s %-34s %10s %10s\n', 'Setup', 'Motor', 'Pitch 5', 'Pitch 10');
for c = 1:numel(C)
    for pre = [true false]
        v5  = min_throw(C(c).f, 5,  pre, h0, T);
        v10 = min_throw(C(c).f, 10, pre, h0, T);
        if pre, mt = 'already at full when released'; else, mt = 'starts 0.25 s after release'; end
        fprintf('%-32s %-34s %7.1f m/s %7.1f m/s\n', C(c).name, mt, v5, v10);
    end
end
fprintf('(Pitch = takeoff pitch angle the autopilot holds. Stall speed is %.1f m/s.)\n', ...
        sqrt(2*fh.mass*9.81/(fh.rho*fh.aero.S*fh.CLmax)));

if exist('OCTAVE_VERSION', 'builtin'), return, end   % (plots below need MATLAB)

%% Plot: throws at 8, 9, 10, 11 m/s, 12x8E, motor running at release, pitch 5 deg
V0s = [8 9 10 11];
cols = [0.85 0.20 0.15; 0.95 0.55 0.10; 0.20 0.60 0.30; 0.10 0.35 0.75];
if ~exist('graphs', 'dir'), mkdir('graphs'); end
fg = figure('Name', 'Hand launch', 'Position', [100 100 1000 700]);
tl = tiledlayout(fg, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl); hold(ax1, 'on'); grid(ax1, 'on');
ax2 = nexttile(tl); hold(ax2, 'on'); grid(ax2, 'on');
ax3 = nexttile(tl); hold(ax3, 'on'); grid(ax3, 'on');
a_st = rad2deg(fh.alpha0L + fh.CLmax/fh.aero.CLa);
for k = 1:numel(V0s)
    [ok, L] = throw_plane(base, V0s(k), 5, true, h0, T);
    if ok, res = 'flies away'; else, res = 'sinks too low'; end
    nm = sprintf('%g m/s throw (%.0f mph): %s', V0s(k), 2.23694*V0s(k), res);
    plot(ax1, L.t, L.h,     'Color', cols(k,:), 'LineWidth', 1.6, 'DisplayName', nm);
    plot(ax2, L.t, L.V,     'Color', cols(k,:), 'LineWidth', 1.6, 'HandleVisibility', 'off');
    plot(ax3, L.t, L.alpha, 'Color', cols(k,:), 'LineWidth', 1.6, 'HandleVisibility', 'off');
end
yline(ax1, 0, '-', 'Ground', 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(ax2, sqrt(2*fh.mass*9.81/(fh.rho*fh.aero.S*fh.CLmax)), '--', 'Stall speed', 'HandleVisibility', 'off');
yline(ax3, a_st, '--', 'Stall angle', 'HandleVisibility', 'off');
ylabel(ax1, 'Height above ground [m]');  ylabel(ax2, 'Airspeed [m/s]');
ylabel(ax3, 'Angle of attack [deg]');    xlabel(ax3, 'Time after release [s]');
ylim(ax3, [-5 30]);
title(ax1, sprintf('Height above ground (a line that drops below %.0f m is a failed launch)', fh.launch_hmin));
title(ax2, 'Airspeed (must stay above stall speed while the motor accelerates the aircraft)');
title(ax3, 'Angle of attack (above the stall angle the wing loses lift)');
lgd = legend(ax1, 'Orientation', 'horizontal');  lgd.Layout.Tile = 'south';
title(tl, {'FireHawk hand-launch simulation: how fast does the throw need to be?', ...
           sprintf('%.2f kg aircraft, APC 12x8E prop at full throttle from release, autopilot holding 5° pitch, released %.0f m up', ...
                   fh.mass, h0)}, ...
      'FontWeight', 'bold');
exportgraphics(fg, fullfile('graphs', 'hand_launch.png'), 'Resolution', 200, 'BackgroundColor', 'current');
exportgraphics(fg, fullfile('graphs', 'hand_launch.pdf'), 'ContentType', 'vector', 'BackgroundColor', 'current');
fprintf('\nSaved to graphs/: hand_launch.png (+ PDF copy)\n');

%% Local functions
function v = min_throw(f, th_deg, prespun, h0, T)
% Bisection: slowest throw speed (to 0.05 m/s) that never sinks below f.launch_hmin
lo = 5;  hi = 16;
for it = 1:8
    m = (lo + hi)/2;
    if throw_plane(f, m, th_deg, prespun, h0, T), hi = m; else, lo = m; end
end
v = hi;
end

function [ok, L] = throw_plane(f, V0, th_deg, prespun, h0, T)
% One throw: nonlinear airframe at 1 ms, autopilot at 50 Hz (one-sample delay),
% X20MG-class servo (small deadband and slop), throttle full.
dt = 0.001;  n = round(T/dt);  k_ctrl = round(f.Ts/dt);
[f.A_sp, f.B_sp, f.aero] = firehawk_plant(f);
tr  = firehawk_trim(f, f.V);   de0 = tr.de;              % cruise trim elevator
if prespun
    w0 = static_prop_speed(f);  t_on = 0;                % motor already at full
else
    w0 = 1;  t_on = 0.25;                                % motor starts after the throw
end
x = [V0; deg2rad(5); 0; deg2rad(10); 0; 0; w0];          % thrown 5 deg up, nose 5 deg above that
db = deg2rad(0.1);  slop = deg2rad(0.15);  rate = deg2rad(600);  tau = f.tau_servo;
u = de0;  u_next = de0;  arm = de0;  surf = de0;  integ = 0;  ilim = f.int_lim/max(f.Ki, eps);
m = ceil(n/20);  L = struct('t', nan(m,1), 'h', nan(m,1), 'V', nan(m,1), 'alpha', nan(m,1));  j = 0;
ok = true;
for i = 1:n
    t = (i-1)*dt;
    if mod(i-1, k_ctrl) == 0
        u = u_next;
        e = deg2rad(th_deg) - x(4);
        integ = min(max(integ + e*f.Ts, -ilim), ilim);
        s = firehawk_gain_scale(x(1), f);                % gains scaled with airspeed (strong at launch speed)
        u_next = min(max(de0 + s*(f.Kp*e + f.Ki*integ - f.Kq*x(3)), -f.de_max), f.de_max);
    end
    err = u - arm;
    if abs(err) > db/2, arm = arm + min(max((err - sign(err)*db/2)/tau, -rate), rate)*dt; end
    if arm - surf > slop/2, surf = arm - slop/2; elseif surf - arm > slop/2, surf = arm + slop/2; end
    thr = double(t >= t_on);
    x = x + firehawk_eom(x, surf, thr, f)*dt;
    if mod(i-1, 20) == 0
        j = j + 1;  L.t(j) = t;  L.h(j) = h0 + x(5);  L.V(j) = x(1);  L.alpha(j) = rad2deg(x(2));
    end
    if h0 + x(5) <= f.launch_hmin, ok = false; break, end
end
L.t = L.t(1:j);  L.h = L.h(1:j);  L.V = L.V(1:j);  L.alpha = L.alpha(1:j);
end

function w = static_prop_speed(f)
% Prop speed at full throttle, standing still (motor torque = prop torque)
x6 = [1; 0; 0; 0; 0; 0];
g = @(w) [0 0 0 0 0 0 1]*firehawk_eom([x6; w], 0, 1, f);
w = fzero(g, [100 3000]);
end
