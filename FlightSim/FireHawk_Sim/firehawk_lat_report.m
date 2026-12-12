%% firehawk_lat_report.m
% Roll and yaw (firehawk_lat_plant):
%   1. Coefficients from the geometry
%   2. Roll, Dutch roll and spiral modes against MIL-F-8785C
%   3. Dihedral needed for a stable spiral
%   4. Roll rate from the ailerons
%   5. Crosswind: rudder needed for a steady sideslip
%   6. Turns: bank, stall speed and power vs radius
%   7. Roll autopilot + yaw damper: margins and a bank step
%
% Ailerons, rudder and inertias are still estimates (firehawk_params), so treat these as
% a first look. Saves three figures to graphs/. A few seconds.

clear fh; firehawk_params;
L = fh.lat;  a = fh.aero;  g0 = 9.81;  IN = 0.0254;
V_st = sqrt(2*fh.mass*g0/(fh.rho*a.S*fh.CLmax));
Vs = [13 18 25];

%% 1. Geometry -> coefficients
fprintf('\n=== 1. Roll/yaw model at %.0f m/s (wing, tail and fuselage from AE Nov 17; ailerons, rudder and inertias still estimated) ===\n', fh.V);
fprintf('Vertical tail: area %.1f in^2, arm %.1f in, volume coefficient %.3f (typical 0.02 to 0.05)\n', ...
        L.Sv/IN^2, L.lv/IN, L.Vv);
fprintf('%-34s %8s   %s\n', 'Coefficient (per rad)', 'Value', 'Meaning');
fprintf('%-34s %+8.3f   %s\n', 'Cn_beta  weathercock stability', L.Cnb, 'must be +  (nose turns into the wind)');
fprintf('%-34s %+8.3f   %s\n', 'Cl_beta  dihedral effect',       L.Clb, 'must be -  (rolls away from a sideslip)');
fprintf('%-34s %+8.3f   %s\n', 'Cl_p     roll damping',          L.Clp, '');
fprintf('%-34s %+8.3f   %s\n', 'Cn_r     yaw damping',           L.Cnr, '');
fprintf('%-34s %+8.3f   %s\n', 'Cl_r     roll from yaw rate',    L.Clr, 'drives the spiral');
fprintf('%-34s %+8.3f   %s\n', 'Cl_da    aileron power',         L.Clda, '');
fprintf('%-34s %+8.3f   %s\n', 'Cn_da    adverse yaw',           L.Cnda, 'nose swings the wrong way at first');
fprintf('%-34s %+8.3f   %s\n', 'Cn_dr    rudder power',          L.Cndr, '');

%% 2. Natural motions
fprintf('\n=== 2. Natural motions with no autopilot (requirement: MIL-F-8785C, small aircraft, cruise) ===\n');
fprintf('%6s | %10s | %9s %8s | %-24s | %s\n', 'Speed', 'Roll time', 'Dutch', 'roll', 'Spiral', 'Verdict');
fprintf('%6s | %10s | %9s %8s | %-24s | %s\n', 'm/s', 'const s', 'period s', 'damping', '', '');
for V = Vs
    f = at_speed(fh, V);  md = lat_modes(firehawk_lat_plant(f));
    ok = md.tau_roll <= 1.4 && md.zeta_dr >= 0.08 && md.zeta_dr*md.wn_dr >= 0.15 && md.wn_dr >= 0.4 && ...
         (md.spiral <= 0 || log(2)/md.spiral >= 20);
    if md.spiral > 0, sp = sprintf('UNSTABLE, doubles in %.0f s', log(2)/md.spiral);
    else, sp = sprintf('stable, halves in %.0f s', log(2)/max(-md.spiral, eps)); end
    fprintf('%6.0f | %10.3f | %9.2f %8.2f | %-24s | %s\n', V, md.tau_roll, 2*pi/md.wd_dr, md.zeta_dr, sp, okstr(ok));
end
fprintf('(Needs: roll time constant under 1.4 s, Dutch roll damping over 0.08, spiral doubling slower than 20 s.)\n');

%% 3. Dihedral sweep
dih = 0:0.25:15;  sp13 = zeros(size(dih));  sp18 = sp13;  zd = sp13;
for i = 1:numel(dih)
    f = fh;  f.dihedral = deg2rad(dih(i));
    m13 = lat_modes(firehawk_lat_plant(at_speed(f, 13)));  m18 = lat_modes(firehawk_lat_plant(at_speed(f, 18)));
    sp13(i) = m13.spiral;  sp18(i) = m18.spiral;  zd(i) = m13.zeta_dr;
end
d13 = interp1(sp13, dih, 0);  d18 = interp1(sp18, dih, 0);
fprintf('\n=== 3. Dihedral (AE: %.1f deg) ===\n', rad2deg(fh.dihedral));
fprintf('Spiral becomes stable above %s of dihedral at 18 m/s and above %s at 13 m/s.\n', degstr(d18, dih(end)), degstr(d13, dih(end)));
fprintf('Dutch roll damping at 13 m/s falls from %.2f (0 deg) to %.2f (%.0f deg): more dihedral trades one for the other.\n', zd(1), zd(end), dih(end));
fprintf('The wing height is included (fh.z_wing = %.1f in above the fuselage centerline): a high wing adds to the dihedral effect.\n', fh.z_wing/0.0254);

%% 4. Roll performance
fprintf('\n=== 4. Roll rate at full aileron (%.0f deg each side) ===\n', rad2deg(fh.da_max));
fprintf('%6s | %12s | %14s | %s\n', 'Speed', 'Roll rate', 'Time to bank', 'Verdict');
fprintf('%6s | %12s | %14s | %s\n', 'm/s', 'deg/s', '60 deg, s', '(needs under 1.7 s)');
for V = Vs
    f = at_speed(fh, V);  [A, B] = firehawk_lat_plant(f);
    r = fly_lat(f, A, B, 3, 'aileron', fh.da_max);
    i60 = find(r.phi >= 60, 1);
    if isempty(i60), t60 = NaN; else, t60 = r.t(i60); end
    fprintf('%6.0f | %12.0f | %14.2f | %s\n', V, max(r.p), t60, okstr(t60 <= 1.7));
end

%% 5. Crosswind (steady sideslip, wings held by aileron)
Vap = 1.3*V_st;  f = at_speed(fh, Vap);  [A, B] = firehawk_lat_plant(f);
fprintf('\n=== 5. Crosswind at approach speed %.1f m/s (1.3 x stall): flying straight with the nose held on the runway line ===\n', Vap);
fprintf('%10s | %9s | %8s %8s | %6s | %s\n', 'Crosswind', 'Sideslip', 'Rudder', 'Aileron', 'Bank', 'Rudder used');
fprintf('%10s | %9s | %8s %8s | %6s | %s\n', 'kt', 'deg', 'deg', 'deg', 'deg', '% of travel');
KT = 0.5144;
for kt = [5 10 15]
    bt = asin(min(kt*KT/Vap, 1));  u = slip_trim(A, B, bt);
    fprintf('%10.0f | %9.1f | %8.1f %8.1f | %6.1f | %5.0f%% %s\n', kt, rad2deg(bt), rad2deg(u(3)), rad2deg(u(2)), rad2deg(u(1)), ...
            100*abs(u(3))/fh.dr_max, okstr(abs(u(3)) <= 0.75*fh.dr_max && abs(u(2)) <= 0.75*fh.da_max));
end
u1 = slip_trim(A, B, 1);                                % per rad of sideslip
b_max = 0.75*fh.dr_max/abs(u1(3));
fprintf('Largest crosswind with 25%% of the rudder left in reserve: %.0f kt (%.1f m/s).\n', Vap*sin(min(b_max, pi/2))/KT, Vap*sin(min(b_max, pi/2)));
fprintf('(This limit only applies if the plane must touch down pointing along the runway. Landing crabbed, nose into the wind, needs no rudder.\n Sideslip beyond about 15 deg is outside what this linear model can be trusted for.)\n');

%% 6. Turns
fprintf('\n=== 6. Level turns at %.0f m/s ===\n', fh.V);
fprintf('%8s | %6s | %7s | %12s | %12s | %10s | %s\n', 'Radius', 'Bank', 'g load', 'Stall speed', 'Speed margin', 'Power', '');
fprintf('%8s | %6s | %7s | %12s | %12s | %10s | %s\n', 'm', 'deg', '', 'm/s', 'x stall', 'vs level', '');
P1 = fh.P_par*fh.V^3 + fh.P_ind/fh.V;
Rs = [40 50 75 100 150 250];
for R = Rs
    ph = atan(fh.V^2/(g0*R));  n = 1/cos(ph);
    Pn = fh.P_par*fh.V^3 + fh.P_ind*n^2/fh.V;
    fprintf('%8.0f | %6.1f | %7.2f | %12.1f | %12.2f | %+9.0f%% | %s\n', R, rad2deg(ph), n, V_st*sqrt(n), fh.V/(V_st*sqrt(n)), ...
            100*(Pn/P1 - 1), okstr(ph <= fh.phi_max && fh.V/(V_st*sqrt(n)) >= 1.3));
end
Rmin = fh.V^2/(g0*tan(fh.phi_max));
fprintf('Tightest turn at the %.0f deg bank limit: %.0f m radius (%.0f m across), one full circle every %.0f s.\n', ...
        rad2deg(fh.phi_max), Rmin, 2*Rmin, 2*pi*Rmin/fh.V);
fprintf('(OK = bank within the limit and airspeed at least 1.3 x the stall speed in that turn. Power is thrust power.)\n');

%% 7. Roll autopilot and yaw damper
fprintf('\n=== 7. Roll autopilot (Kphi %.2f, Kp %.2f) + yaw damper (Kr %.2f) + rudder mix (%.1f x aileron), gains scaled with airspeed ===\n', fh.Kphi, fh.Kp_roll, fh.Kr_yaw, fh.K_ari);
fprintf('%6s | %7s %7s %7s | %7s %7s | %8s | %s\n', 'Speed', 'Aileron', 'loop', '', 'Rudder', 'loop', 'Stable?', 'Verdict');
fprintf('%6s | %7s %7s %7s | %7s %7s | %8s | %s\n', 'm/s', 'PM deg', 'GM dB', 'wc r/s', 'PM deg', 'GM dB', '', sprintf('(PM >= %d, GM >= %d)', fh.PM_req, fh.GM_req));
worstPM = Inf;  worstGM = Inf;
for V = [13 15 18 22 25]
    f = at_speed(fh, V);  [A, B] = firehawk_lat_plant(f);  s = firehawk_gain_scale(V, f);
    ra = firehawk_lat_loop(f, A, B, s, 'aileron');  rr = firehawk_lat_loop(f, A, B, s, 'rudder');
    ok = ra.maxpole < 1 && ra.PM >= fh.PM_req && ra.GM_up >= fh.GM_req && rr.PM >= fh.PM_req && rr.GM_up >= fh.GM_req;
    fprintf('%6.0f | %7s %7.1f %7.2f | %7s %7.1f | %8s | %s\n', V, pmstr(ra.PM), ra.GM_up, ra.wc, pmstr(rr.PM), rr.GM_up, ...
            yesno(ra.maxpole < 1), okstr(ok));
    worstPM = min([worstPM ra.PM rr.PM]);  worstGM = min([worstGM ra.GM_up rr.GM_up]);
end
fprintf('Worst case: phase margin %.1f deg, gain margin %.1f dB.  ("none" = that loop never reaches gain 1, so it has no phase margin to lose.)\n', worstPM, worstGM);

f = at_speed(fh, fh.V);  [A, B] = firehawk_lat_plant(f);
r1 = fly_lat(f, A, B, 8, 'bank', deg2rad(30));
f0 = f;  f0.K_ari = 0;                                  % for the graph: the same step without the rudder mix
r0 = fly_lat(f0, A, B, 8, 'bank', deg2rad(30));
fprintf('\nBank command 0 -> 30 deg:\n');
fprintf('%-44s | %10s | %10s | %12s | %12s | %11s | %s\n', '', '90% time s', 'Overshoot', 'Max sideslip', 'Max aileron', 'Max rudder', 'Final bank');
ff = fh;  ff.flap = 1;  V_lf = 1.3*sqrt(2*fh.mass*g0/(fh.rho*a.S*(fh.CLmax + fh.flap_dCLmax)));   % landing approach speed with flaps
Vb = [fh.V, 13, V_lf];
for iv = 1:3
    if iv == 3, fb = at_speed(ff, Vb(iv)); lab = sprintf('%.1f m/s, flaps (landing)', Vb(iv)); else, fb = at_speed(fh, Vb(iv)); lab = sprintf('%.0f m/s', Vb(iv)); end
    [Ab, Bb] = firehawk_lat_plant(fb);
    for k = 1:3
        g = fb;
        if k == 1, nm = 'mix + yaw damper'; elseif k == 2, g.K_ari = 0; nm = 'yaw damper only'; else, g.K_ari = 0; g.Kr_yaw = 0; nm = 'neither'; end
        r = fly_lat(g, Ab, Bb, 8, 'bank', deg2rad(30));
        i90 = find(r.phi >= 27, 1);
        fprintf('%-44s | %10.2f | %9.1f%% | %10.1f deg | %10.1f deg | %9.1f deg | %.1f deg\n', [lab ': ' nm], r.t(i90) - 1, ...
                100*max(0, max(r.phi)/30 - 1), max(abs(r.beta)), max(abs(r.da)), max(abs(r.dr)), r.phi(end));
    end
end
fprintf('(Max sideslip is the nose lagging behind the turn as the plane rolls in. The rudder mix is what keeps it small:\n');
fprintf(' without it the sideslip and the dihedral effect fight the roll, most of all at low speed.)\n');

if exist('OCTAVE_VERSION', 'builtin'), return, end   % (plots below need MATLAB)

%% Figures
fg = figure('Name', 'Bank step', 'Position', [80 80 1000 760]);
tl = tiledlayout(fg, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, r1.t, r1.phi, 'LineWidth', 1.8, 'DisplayName', 'Rudder mix + yaw damper');
plot(ax, r0.t, r0.phi, '--', 'LineWidth', 1.4, 'DisplayName', 'Yaw damper only (no mix)');
plot(ax, [0 1 1 8], [0 0 30 30], ':', 'LineWidth', 1.2, 'DisplayName', 'Commanded bank');
ylabel(ax, 'Bank angle [deg]');  title(ax, 'Bank angle');
lgd = legend(ax, 'Orientation', 'horizontal');  lgd.Layout.Tile = 'south';
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, r1.t, r1.beta, 'LineWidth', 1.8, 'HandleVisibility', 'off');
plot(ax, r0.t, r0.beta, '--', 'LineWidth', 1.4, 'HandleVisibility', 'off');
ylabel(ax, 'Sideslip [deg]');  title(ax, 'Sideslip (the tail wagging: the yaw damper calms it)');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, r1.t, r1.da, 'LineWidth', 1.6, 'DisplayName', 'Aileron');
plot(ax, r1.t, r1.dr, 'LineWidth', 1.6, 'DisplayName', 'Rudder');
ylabel(ax, 'Deflection [deg]');  xlabel(ax, 'Time [s]');  title(ax, 'Control surfaces (with yaw damper)');
legend(ax, 'Location', 'northeast');
title(tl, {'FireHawk roll autopilot: 30 deg bank command', ...
           sprintf('Linear roll/yaw model at %.0f m/s. Geometry is estimated, not measured', fh.V)}, 'FontWeight', 'bold');
firehawk_savefig(fg, 'lat_bank_step');

fg = figure('Name', 'Turns', 'Position', [120 100 1000 560]);
tl = tiledlayout(fg, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
Rr = linspace(30, 300, 200);  php = atan(fh.V^2./(g0*Rr));  nn = 1./cos(php);
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, Rr, rad2deg(php), 'LineWidth', 1.8);
yline(ax, rad2deg(fh.phi_max), '--', sprintf('Bank limit (%.0f deg)', rad2deg(fh.phi_max)));
xlabel(ax, 'Turn radius [m]');  ylabel(ax, 'Bank angle needed [deg]');  title(ax, 'Bank angle');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, Rr, V_st*sqrt(nn), 'LineWidth', 1.8, 'DisplayName', 'Stall speed in the turn');
plot(ax, Rr, 1.3*V_st*sqrt(nn), '--', 'LineWidth', 1.4, 'DisplayName', '1.3 x stall speed');
yline(ax, fh.V, ':', 'Cruise speed', 'HandleVisibility', 'off');
xlabel(ax, 'Turn radius [m]');  ylabel(ax, 'Airspeed [m/s]');  title(ax, 'Stall speed rises in a turn');
legend(ax, 'Location', 'northeast');
title(tl, sprintf('FireHawk level turns at %.0f m/s', fh.V), 'FontWeight', 'bold');
firehawk_savefig(fg, 'lat_turns');

fg = figure('Name', 'Dihedral', 'Position', [160 120 900 520]);
ax = axes(fg);  hold(ax, 'on');  grid(ax, 'on');
plot(ax, dih, sp13, 'LineWidth', 1.8, 'DisplayName', '13 m/s');
plot(ax, dih, sp18, 'LineWidth', 1.8, 'DisplayName', '18 m/s');
yline(ax, 0, '-', 'HandleVisibility', 'off');
xline(ax, rad2deg(fh.dihedral), ':', 'AE dihedral', 'HandleVisibility', 'off');
xlabel(ax, 'Wing dihedral [deg]');  ylabel(ax, 'Spiral growth rate [1/s]');
title(ax, {'FireHawk spiral stability vs. dihedral (no autopilot)', 'Above zero a small bank slowly tightens into a spiral dive. Below zero the wings level themselves.'});
legend(ax, 'Location', 'northeast');
firehawk_savefig(fg, 'lat_dihedral');
fprintf('\nSaved to graphs/: lat_bank_step.png, lat_turns.png, lat_dihedral.png (+ PDF copies)\n');

%% Local functions
function f = at_speed(fh, V)
% fh at another airspeed (re-trims so the pitch attitude is right)
f = fh;  f.V = V;
[f.A_sp, f.B_sp, f.aero] = firehawk_plant(f);
f.trim = firehawk_trim(f, V);
end

function md = lat_modes(A)
% Sort the four roots into roll (fast real), spiral (slow real) and Dutch roll (the pair)
p = eig(A);
c = p(abs(imag(p)) > 1e-6);  rl = sort(real(p(abs(imag(p)) <= 1e-6)));
md.tau_roll = -1/rl(1);  md.spiral = rl(end);
md.wn_dr = abs(c(1));  md.zeta_dr = -real(c(1))/abs(c(1));  md.wd_dr = abs(imag(c(1)));
end

function u = slip_trim(A, B, beta)
% Steady straight sideslip: solve for [bank; aileron; rudder] that hold sideslip beta with no rates
M = [A(1:3,4), B(1:3,:)];
u = M\(-A(1:3,1)*beta);
end

function r = fly_lat(f, A, B, T, mode, amp)
% Time response of the linear roll/yaw model with real servos (lag + rate limit) at 1 ms.
%   mode 'aileron': hold the aileron command at amp, rudder off, no autopilot
%   mode 'bank'   : roll autopilot + yaw damper, bank command steps to amp at t = 1 s
dt = 0.001;  n = round(T/dt);  kc = round(f.Ts/dt);  s = firehawk_gain_scale(f.V, f);
al = f.tau_wash/(f.tau_wash + f.Ts);  d = max(1, round(f.delaySamples));
x = zeros(4,1);  srv = [0; 0];  line = zeros(2, d);  u_app = [0; 0];  rw = 0;  r_prev = 0;
lim = [f.da_max; f.dr_max];
r = struct('t', zeros(n,1), 'beta', zeros(n,1), 'p', zeros(n,1), 'phi', zeros(n,1), 'da', zeros(n,1), 'dr', zeros(n,1));
for i = 1:n
    t = (i-1)*dt;
    if mod(i-1, kc) == 0
        if strcmp(mode, 'bank')
            u_app = line(:, d);                                    % the command computed d samples ago
            rw = al*(rw + x(3) - r_prev);  r_prev = x(3);
            ref = amp*(t >= 1);
            c = [s*(f.Kphi*(ref - x(4)) - f.Kp_roll*x(2)); -s*f.Kr_yaw*rw];
            c(1) = min(max(c(1), -lim(1)), lim(1));
            c(2) = c(2) + f.K_ari*c(1);                            % rudder mix: follows the (limited) aileron command
            c = min(max(c, -lim), lim);
            line = [c, line(:, 1:d-1)];
        else
            u_app = [amp; 0];
        end
    end
    srv = srv + min(max((u_app - srv)/f.tau_servo, -f.servo_rate), f.servo_rate)*dt;
    k1 = A*x + B*srv;  k2 = A*(x + dt/2*k1) + B*srv;  k3 = A*(x + dt/2*k2) + B*srv;  k4 = A*(x + dt*k3) + B*srv;
    x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    r.t(i) = t + dt;  r.beta(i) = rad2deg(x(1));  r.p(i) = rad2deg(x(2));  r.phi(i) = rad2deg(x(4));
    r.da(i) = rad2deg(srv(1));  r.dr(i) = rad2deg(srv(2));
end
end

function s = degstr(d, dmax)
if isnan(d), s = sprintf('more than %.0f deg', dmax); else, s = sprintf('%.1f deg', d); end
end

function s = okstr(b)
if b, s = 'OK'; else, s = 'CHECK'; end
end

function s = yesno(b)
if b, s = 'yes'; else, s = 'NO'; end
end

function s = pmstr(pm)
if isfinite(pm), s = sprintf('%.1f', pm); else, s = 'none'; end
end
