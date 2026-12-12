%% firehawk_servo_compare.m
% SG90 vs Xwave X20MG on the nonlinear model with the normal pitch controller
% (PI on pitch + rate damping, 50 Hz, one-sample delay, airspeed-scaled gains).
%
% Both servos are rated 0.10 s/60 deg. The difference is
%   deadband  commands smaller than this are ignored
%   slop      gear play between the servo and the surface
% both in elevator degrees (full PWM range = +/-25 deg).
%
% Flight (40 s, 18 m/s, throttle fixed at trim):
%    0-2 s  level        2-8 s  +3 deg pitch command     8-20 s  calm, hold level
%   20-40 s light turbulence (filtered random moment, 0.25 deg RMS of elevator, same for every servo)
% Two CGs: target (5% MAC unstable) and the aft limit (8% MAC).
%
% Saves two figures to graphs/ and prints a summary table. About 1 minute.

clear fh S R CG; firehawk_params;   % clear S/R/CG: other scripts (tecs_check) use the same names

%% Servo models. Source for each number in the comment.
S    = struct('name', 'SG90 (plastic gear, analog)', 'color', [0.85 0.20 0.15], ...
    'db', 0.5,  ...   % deadband: 10 us (SG90 datasheet) = 0.5 deg of elevator
    'slop', 1.0, ...  % gear slop: estimate for plastic gears; measure on the bench
    'rate', 600);     % 0.10 s/60 deg at 4.8 V (datasheet)
S(2) = struct('name', 'Xwave X20MG (metal gear, digital)', 'color', [0.10 0.35 0.75], ...
    'db', 0.1,  ...   % deadband: ~2 us, typical digital servo (Xwave doesn't publish it)
    'slop', 0.15, ... % gear slop: estimate for metal gears; measure on the bench
    'rate', 600);     % 0.10 s/60 deg at 6 V (Motion RC spec)
S(3) = struct('name', 'Perfect servo (reference)', 'color', [0.62 0.62 0.62], ...
    'db', 0, 'slop', 0, 'rate', 600);
tau = fh.tau_servo;   % servo lag, same for all three

CG = struct('name', {sprintf('Nominal CG (%.0f%% MAC unstable)', -100*fh.SM_target), ...
                     sprintf('Aft CG limit (%.0f%% MAC unstable)', -100*fh.SM_aft)}, ...
            'SM', {fh.SM_target, fh.SM_aft});
T = 40;  dt = 0.001;  Ts = fh.Ts;  n = round(T/dt);  k_ctrl = round(Ts/dt);
t = (0:n-1)'*dt;

%% Same turbulence for every run, and the same on every computer
gust = zeros(n,1);  tg = 0.5;  sg = deg2rad(0.25);
w = fixed_randn(n, 20261112);
for i = 2:n
    gust(i) = gust(i-1) - gust(i-1)/tg*dt + sg*sqrt(2*dt/tg)*w(i);
end
gust(t < 20) = 0;

%% Fly every servo at every CG
R = struct();
for c = 1:numel(CG)
    f = fh;
    [~, ~, info] = firehawk_plant(f);
    f.x_cg = info.x_np - CG(c).SM*info.cbar;          % move the CG
    [f.A_sp, f.B_sp, f.aero] = firehawk_plant(f);
    tr = firehawk_trim(f, f.V);
    for s = 1:numel(S)
        [th, de, V] = fly(f, tr, S(s), tau, gust, t, dt, k_ctrl);
        R(c,s).th = rad2deg(th - tr.theta);           % pitch relative to trim [deg]
        R(c,s).de = rad2deg(de);                      % elevator surface [deg]
        R(c,s).V  = V;
        calm = t >= 12 & t < 20;  turb = t >= 20;
        R(c,s).wobble = max(R(c,s).th(calm)) - min(R(c,s).th(calm));   % peak-to-peak
        R(c,s).turb   = sqrt(mean(R(c,s).th(turb).^2));                % RMS
        R(c,s).turbmax = max(abs(R(c,s).th(turb)));
    end
end

%% Summary table
fprintf('\n=== Servo comparison: pitch holding on the nonlinear FireHawk model ===\n');
fprintf('%-30s %-36s %14s %14s %12s\n', 'CG case', 'Servo', 'Calm wobble', 'Turbulence', 'Turb. max');
fprintf('%-30s %-36s %14s %14s %12s\n', '', '', '(deg, p-p)', '(deg, RMS)', '(deg)');
for c = 1:numel(CG)
    for s = 1:numel(S)
        fprintf('%-30s %-36s %14.2f %14.2f %12.2f\n', CG(c).name, S(s).name, ...
                R(c,s).wobble, R(c,s).turb, R(c,s).turbmax);
    end
end

if exist('OCTAVE_VERSION', 'builtin'), return, end   % (plots below need MATLAB)

%% Figure 1: pitch vs time, both CG cases, plus the elevator at aft CG
if ~exist('graphs', 'dir'), mkdir('graphs'); end
f1 = figure('Name', 'Servo comparison - time history', 'Position', [80 80 1100 820]);
tl = tiledlayout(f1, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
for c = 1:numel(CG)
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
    phases(ax, [-4 6]);
    for s = [3 1 2]
        ls = '-';  lw = 1.6;  if s == 3, ls = '--';  lw = 1.2; end
        plot(ax, t, R(c,s).th, ls, 'Color', S(s).color, 'LineWidth', lw, 'DisplayName', S(s).name);
    end
    plot(ax, t, 3*(t >= 2 & t < 8), ':', 'Color', [0.75 0.75 0.75], 'LineWidth', 1.2, 'DisplayName', 'Pitch command');
    ylabel(ax, 'Pitch from trim [deg]');
    title(ax, sprintf('%s: calm-air wobble SG90 %.1f deg vs X20MG %.1f deg (peak-to-peak)', ...
          CG(c).name, R(c,1).wobble, R(c,2).wobble));
    if c == 1
        lgd = legend(ax, 'Orientation', 'horizontal');
        lgd.Layout.Tile = 'south';                     % one shared legend under all plots
    end
    ylim(ax, [-4 6]);
end
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
allde = [R(2,:).de];                                   % n x 3 (one column per servo)
yl = [floor(min(allde(:)))-0.5, ceil(max(allde(:)))+1];
phases(ax, yl);
for s = [3 1 2]
    ls = '-';  if s == 3, ls = '--'; end
    plot(ax, t, R(2,s).de, ls, 'Color', S(s).color, 'LineWidth', 1.3, 'DisplayName', S(s).name);
end
ylabel(ax, 'Elevator [deg]');  xlabel(ax, 'Time [s]');  ylim(ax, yl);
title(ax, 'Elevator position at the aft CG limit (what the servo actually does)');
title(tl, {'FireHawk pitch hold: SG90 vs Xwave X20MG servo', ...
           'Nonlinear model, 18 m/s cruise, same autopilot, same gusts. Only the servo changes.'}, ...
      'FontWeight', 'bold');
exportgraphics(f1, fullfile('graphs', 'servo_compare_time.png'), 'Resolution', 200, 'BackgroundColor', 'current');
exportgraphics(f1, fullfile('graphs', 'servo_compare_time.pdf'), 'ContentType', 'vector', 'BackgroundColor', 'current');

%% Figure 2: summary bars
f2 = figure('Name', 'Servo comparison - summary', 'Position', [120 120 1000 420]);
tl2 = tiledlayout(f2, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
metric = {'wobble', 'turb'};
ttl = {'Calm air: pitch wobble (peak-to-peak)', 'Light turbulence: pitch error (RMS)'};
for m = 1:2
    ax = nexttile(tl2);
    Y = zeros(numel(CG), numel(S));
    for c = 1:numel(CG), for s = 1:numel(S), Y(c,s) = R(c,s).(metric{m}); end, end
    b = bar(ax, Y, 'grouped');
    for s = 1:numel(S), b(s).FaceColor = S(s).color; b(s).DisplayName = S(s).name; end
    for s = 1:numel(S)
        text(ax, b(s).XEndPoints, b(s).YEndPoints, compose('%.2f', Y(:,s).'), ...
             'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 9);
    end
    set(ax, 'XTickLabel', {CG.name});  grid(ax, 'on');
    ylim(ax, [0, 1.15*max(Y(:))]);                     % room for the value labels
    ylabel(ax, 'Pitch error [deg]');  title(ax, ttl{m});
    if m == 1
        lgd2 = legend(ax, 'Orientation', 'horizontal');
        lgd2.Layout.Tile = 'south';
    end
end
title(tl2, 'FireHawk pitch-hold accuracy by servo (lower is better)', 'FontWeight', 'bold');
exportgraphics(f2, fullfile('graphs', 'servo_compare_summary.png'), 'Resolution', 200, 'BackgroundColor', 'current');
exportgraphics(f2, fullfile('graphs', 'servo_compare_summary.pdf'), 'ContentType', 'vector', 'BackgroundColor', 'current');
fprintf('\nSaved to graphs/: servo_compare_time.png, servo_compare_summary.png (+ PDF copies)\n');

%% Local functions
function [th, de, V] = fly(f, tr, sv, tau, gust, t, dt, k_ctrl)
% Nonlinear airframe at 1 ms, controller at 50 Hz with one-sample delay,
% servo = deadband + lag + rate limit, then gear slop (backlash) to the surface.
n = numel(t);
x = tr.x0;  thr = tr.thr;  de0 = tr.de;
db = deg2rad(sv.db);  slop = deg2rad(sv.slop);  rate = deg2rad(sv.rate);
u_cmd = de0;  u_next = de0;  arm = de0;  surf = de0;  integ = 0;
ilim = f.int_lim / max(f.Ki, eps);
th = zeros(n,1);  de = zeros(n,1);  V = zeros(n,1);
for i = 1:n
    if mod(i-1, k_ctrl) == 0                               % autopilot step (50 Hz)
        u_cmd = u_next;                                    % last step's command arrives now
        ref = tr.theta + deg2rad(3)*(t(i) >= 2 && t(i) < 8);
        e = ref - x(4);
        integ = min(max(integ + e*f.Ts, -ilim), ilim);
        u = de0 + firehawk_gain_scale(x(1), f)*(f.Kp*e + f.Ki*integ - f.Kq*x(3));
        u_next = min(max(u, -f.de_max), f.de_max);
    end
    err = u_cmd - arm;                                     % servo: ignores errors inside the deadband
    if abs(err) > db/2
        v = (err - sign(err)*db/2)/tau;
        arm = arm + min(max(v, -rate), rate)*dt;
    end
    if arm - surf > slop/2,  surf = arm - slop/2;          % gear slop: surface only moves when
    elseif surf - arm > slop/2, surf = arm + slop/2; end   % the gears take up the play
    xd = firehawk_eom(x, surf + gust(i), thr, f);
    x = x + xd*dt;
    th(i) = x(4);  de(i) = surf;  V(i) = x(1);
end
end

function w = fixed_randn(n, seed)
% n normally-distributed random numbers from a fixed, simple generator
% (Park-Miller "minimal standard" + Box-Muller). Same numbers on any computer.
m = 2147483647;  s = seed;  u = zeros(2*n, 1);
for i = 1:2*n
    s = mod(16807*s, m);  u(i) = s/m;
end
w = sqrt(-2*log(u(1:n))).*cos(2*pi*u(n+1:2*n));
end

function phases(ax, yl)
% Light shading + labels for the three parts of the flight (yl = the axis y-limits)
% semi-transparent so it reads in both MATLAB's light and dark themes
patch(ax, [2 8 8 2], [yl(1) yl(1) yl(2) yl(2)], [0.5 0.5 0.5], 'FaceAlpha', 0.18, 'EdgeColor', 'none', 'HandleVisibility', 'off');
patch(ax, [20 40 40 20], [yl(1) yl(1) yl(2) yl(2)], [0.9 0.6 0.1], 'FaceAlpha', 0.12, 'EdgeColor', 'none', 'HandleVisibility', 'off');
text(ax, 5, yl(2), '3 deg pitch command', 'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', 'FontSize', 9);
text(ax, 14, yl(2), 'calm air: hold level', 'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', 'FontSize', 9);
text(ax, 30, yl(2), 'light turbulence', 'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', 'FontSize', 9);
end
