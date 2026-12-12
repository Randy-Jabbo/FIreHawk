%% firehawk_landing_check.m
% Approach, flare and belly landing on the nonlinear model. Four setups:
% clean, flaps, airbrakes (both ailerons up), flaps + airbrakes.
%
%   1. Motor-off glide angle for each setup
%   2. Landing flights: approach at 1.3 x stall + 0.3 x wind on a steady descent, then
%      flare with the motor off. Calm air and 5, 10, 15 kt headwind, two CGs, N_seq gust
%      sequences per wind case (vertical gusts are 10% of the wind, MIL-F-8785C).
%   3. Approach speed, touchdown speed and ground needed past a 15 m tree line
%   4. Share of acceptable landings at each wind speed
%
% Saves graphs/landing.png. About 25 minutes (248 landings); set N_seq = 2 for a quick look.
%
% Verdicts: OK    sink at touchdown <= 1.0 m/s
%           FIRM  1.0 to 2.0 m/s
%           HARD  over 2.0 m/s, or more than 5 deg past the stall angle
%           LOST CONTROL  the autopilot lost the plane before the ground
%
% Assumptions:
%   - Flap and airbrake numbers are textbook estimates (fh.flap_*, fh.brake_*), maybe 30-50% off.
%   - With flaps or airbrakes the flare starts at 1 m or less, which needs a rangefinder, not a baro.
%   - Pitch plane only, perfect sensors, no crosswind.
%   - Ground effect is a textbook formula. Vertical gusts fade near the ground (see fly_landing).
%   - Full wind speed is used as headwind all the way down, so real landings run a bit longer.
%   - Pitch margins are only checked from 13 to 25 m/s; some approaches are slower.

clear fh W CG R K S ST Smax; firehawk_params;
g0 = 9.81;  a = fh.aero;  KT = 0.5144;  h_obst = 15;
N_seq = 10;                                             % gust sequences per wind case
seed0 = 20261116;                                       % first random seed; sequence q uses seed0 + q - 1
K = struct('name', {'Clean', 'Flaps', 'Airbrakes', 'Flaps + airbrakes'}, 'flap', {0, 1, 0, 1}, 'brake', {0, 0, 1, 1}, ...
           'color', {[0.62 0.62 0.62], [0.10 0.45 0.85], [0.95 0.55 0.10], [0.20 0.60 0.30]});
for i = 1:numel(K)
    dCLmax = K(i).flap*fh.flap_dCLmax + K(i).brake*fh.brake_dCLmax;
    dCL    = K(i).flap*fh.flap_dCL    + K(i).brake*fh.brake_dCL;
    K(i).V_st    = sqrt(2*fh.mass*g0/(fh.rho*a.S*(fh.CLmax + dCLmax)));     % stall speed
    K(i).a_st    = fh.alpha0L + (fh.CLmax + dCLmax - dCL)/a.CLa;            % stall angle
    K(i).V_app   = fh.land.V_factor*K(i).V_st;                              % approach speed
    K(i).h_flare = fh.land.h_flare(i);
    f = fh;  f.flap = K(i).flap;  f.brake = K(i).brake;
    K(i).z = glide_trim(f, K(i).V_app);                                     % motor-off glide at the approach speed
end

%% 1. Motor-off glide
fprintf('\n=== 1. Gliding with the motor off (target CG) ===\n');
fprintf('%-18s | %6s | %8s | %10s | %10s | %11s | %9s | %s\n', '', 'Stall', 'Airspeed', 'Sink rate', 'Glide path', 'Glide ratio', 'Angle of', 'Margin to');
fprintf('%-18s | %6s | %8s | %10s | %10s | %11s | %9s | %s\n', '', 'm/s', 'm/s', 'm/s', 'deg', '', 'attack', 'stall deg');
for i = 1:numel(K)
    f = fh;  f.flap = K(i).flap;  f.brake = K(i).brake;
    for m = [1.2 1.3 1.5]
        V = m*K(i).V_st;  z = glide_trim(f, V);         % [alpha; elevator; flight path]
        fprintf('%-18s | %6.1f | %8.1f | %10.2f | %10.1f | %11.1f | %9.1f | %9.1f\n', K(i).name, K(i).V_st, V, V*sin(-z(3)), rad2deg(-z(3)), ...
                1/tan(-z(3)), rad2deg(z(1)), rad2deg(K(i).a_st - z(1)));
    end
end
fprintf('(Three rows each: 1.2, 1.3 and 1.5 x that setup''s stall speed. 1.3 x is the approach speed.\n');
fprintf(' Glide path is the steepest steady descent: any steeper and the plane speeds up.)\n');

%% 2. Landing flights
h0 = 15;                                                % [m] start height above the landing spot
W  = struct('name', {'Calm', '5 kt wind', '10 kt wind', '15 kt wind'}, 'kt', {0, 5, 10, 15});   % landing into the wind
CG = struct('name', {sprintf('Target CG (%.0f%% MAC unstable)', -100*fh.SM_target), ...
                     sprintf('Aft CG limit (%.0f%% MAC unstable)', -100*fh.SM_aft)}, ...
            'SM', {fh.SM_target, fh.SM_aft});
fprintf('\n=== 2. Landings into the wind: approach at %.1f x stall + %.1f x wind speed, sinking %.1f m/s, then flare ===\n', ...
        fh.land.V_factor, fh.land.gust_add, fh.land.sink_app);
fprintf('Each wind case is flown %d times with a different random gust sequence. Calm air has no gusts, so it is flown once.\n', N_seq);
fprintf('%-10s %-18s %-11s | %8s %6s | %6s %6s %6s | %6s %6s | %6s | %-26s\n', 'CG', 'Setup', 'Air', 'approach', 'touch', 'sink', 'sink', 'worst', ...
        'flare', 'slide', 'worst', 'Landings');
fprintf('%-10s %-18s %-11s | %8s %6s | %6s %6s %6s | %6s %6s | %6s | %-26s\n', '', '', '', 'speed', 'speed', 'median', 'worst', 'drop', ...
        'length', 'length', 'stall', '');
fprintf('%-10s %-18s %-11s | %8s %6s | %6s %6s %6s | %6s %6s | %6s | %-26s\n', '', '', '', 'm/s', 'm/s', 'm/s', 'm/s', 'cm', 'm', 'm', 'margin', '');
R = struct();  ST = struct();  cgs = {'Target', 'Aft limit'};
for c = 1:numel(CG)
    for i = 1:numel(K)
        f = fh;  f.flap = K(i).flap;  f.brake = K(i).brake;  f.land.h_flare = K(i).h_flare;
        f.x_cg = fh.aero.x_np - CG(c).SM*fh.aero.cbar;
        [f.A_sp, f.B_sp, f.aero] = firehawk_plant(f);
        f.tecs.Vmin = 1.2*K(i).V_st;                                % landing: allow the slower approach speed
        for k = 1:numel(W)
            V_app = K(i).V_app + fh.land.gust_add*W(k).kt*KT;       % faster approach in wind
            f.V = V_app;  f.trim = firehawk_trim(f, V_app);         % start trimmed at the approach speed
            if W(k).kt == 0, ns = 1; else, ns = N_seq; end
            st = struct('V_app', V_app, 'n', ns, 'sink', NaN(ns,1), 'V_td', NaN(ns,1), 'flare', NaN(ns,1), 'slide', NaN(ns,1), ...
                        'margin', NaN(ns,1), 'code', zeros(ns,1));
            for q = 1:ns
                r = fly_landing(f, h0, V_app, W(k).kt*KT, W(k).kt, seed0 + q - 1, K(i).a_st);
                r.slide  = max(r.Vg_td, 0)^2/(2*fh.land.mu*g0);
                r.margin = rad2deg(K(i).a_st) - r.a_max;
                if r.lost || ~r.landed,                   code = 4;     % lost control (or never reached the ground)
                elseif r.sink_td > 2.0 || r.margin < -5,  code = 3;     % hard
                elseif r.sink_td > 1.0,                   code = 2;     % firm
                else,                                     code = 1;     % OK
                end
                st.code(q) = code;  st.margin(q) = r.margin;
                if r.landed
                    st.sink(q) = r.sink_td;  st.V_td(q) = r.V_td;  st.flare(q) = r.flare_len;  st.slide(q) = r.slide;
                end
                if q == 1
                    if c == 1 && i == 1 && k == 1, R = r; else, R(c,i,k) = r; end
                end
            end
            st.counts = [sum(st.code == 1), sum(st.code == 2), sum(st.code == 3), sum(st.code == 4)];
            st.text   = sprintf('OK %2d  firm %2d  hard %2d  lost %2d', st.counts);
            ok = ~isnan(st.sink);
            fprintf('%-10s %-18s %-11s | %8.1f %6.1f | %6.2f %6.2f %6.1f | %6.0f %6.0f | %6.1f | %s\n', cgs{c}, K(i).name, W(k).name, ...
                    V_app, mean(st.V_td(ok)), median(st.sink(ok)), max(st.sink(ok)), 100*max(st.sink(ok))^2/(2*g0), ...
                    mean(st.flare(ok)), mean(st.slide(ok)), min(st.margin), st.text);
            if c == 1 && i == 1 && k == 1, ST = st; else, ST(c,i,k) = st; end
        end
    end
end
fprintf('(%s and %s. Speeds are airspeed. sink = how fast it is descending at touchdown.\n', CG(1).name, CG(2).name);
fprintf(' worst drop = the height a dead drop would need to hit as hard as the worst landing. flare and slide lengths are averages;\n');
fprintf(' slide uses friction %.1f on grass. worst stall margin = closest any landing came to the stall angle (negative = past it, where lift has levelled off).\n', fh.land.mu);
fprintf(' Landings: OK = sink 1.0 m/s or less; firm = 1.0 to 2.0 m/s; hard = over 2.0 m/s, or more than 5 deg past the stall angle; lost = lost control.\n');
fprintf(' Flare heights: %s m, in the order of section 1.)\n', mat2str(fh.land.h_flare));

%% 3. Summary: how fast it comes in and how much open ground it needs
c = 2;                                                  % aft CG limit
fprintf('\n=== 3. Summary at the aft CG limit: open ground needed beyond a %d m tree line ===\n', h_obst);
fprintf('%-18s %-11s | %8s %6s | %9s | %8s %6s %6s | %8s %8s | %s\n', 'Setup', 'Wind', 'Approach', 'Touch', 'Steepest', 'Descent', 'Flare', 'Slide', 'TOTAL', 'TOTAL', 'Landings');
fprintf('%-18s %-11s | %8s %6s | %9s | %8s %6s %6s | %8s %8s | %s\n', '', '', 'speed', 'speed', 'descent', 'm', 'm', 'm', 'average', 'longest', '');
fprintf('%-18s %-11s | %8s %6s | %9s | %8s %6s %6s | %8s %8s | %s\n', '', '', 'm/s', 'm/s', 'deg', '', '', '', 'm', 'm', '');
S = NaN(numel(K), numel(W));  Smax = S;
for i = 1:numel(K)
    f = fh;  f.flap = K(i).flap;  f.brake = K(i).brake;
    for k = 1:numel(W)
        st = ST(c,i,k);  ok = ~isnan(st.sink);
        z  = glide_trim(f, st.V_app);                   % motor-off glide at this approach speed
        Vg = st.V_app*cos(z(3)) - W(k).kt*KT;  sk = st.V_app*sin(-z(3));
        d1 = (h_obst - K(i).h_flare)*Vg/sk;             % motor-off descent from the tree tops to the flare
        if any(ok)
            S(i,k) = d1 + mean(st.flare(ok) + st.slide(ok));  Smax(i,k) = d1 + max(st.flare(ok) + st.slide(ok));
        end
        fprintf('%-18s %-11s | %8.1f %6.1f | %9.1f | %8.0f %6.0f %6.0f | %8.0f %8.0f | %s\n', K(i).name, W(k).name, st.V_app, mean(st.V_td(ok)), ...
                atand(sk/Vg), d1, mean(st.flare(ok)), mean(st.slide(ok)), S(i,k), Smax(i,k), st.text);
    end
end
fprintf('(Speeds are airspeed: into a wind the plane crosses the ground slower by the wind speed (10 kt = %.1f m/s).\n', 10*KT);
fprintf(' Descent = motor-off glide from the tree tops down to the flare height. TOTAL = descent + flare + slide, from clearing the\n');
fprintf(' trees to stopped: the average over the %d gust sequences, and the longest of them.)\n', N_seq);
fprintf('In calm air, flaps + airbrakes needs %.0f%% of the open ground the clean plane needs.\n', 100*S(4,1)/S(1,1));

%% 4. The wind limit: share of landings that were OK or firm (not hard, not lost), both CGs together
fprintf('\n=== 4. Wind limit: landings that were OK or firm, out of %d per cell (both CG positions) ===\n', 2*N_seq);
fprintf('%-18s |', 'Setup');
for k = 2:numel(W), fprintf(' %12s |', W(k).name); end
fprintf('\n');
for i = 1:numel(K)
    fprintf('%-18s |', K(i).name);
    for k = 2:numel(W)
        g = ST(1,i,k).counts(1) + ST(1,i,k).counts(2) + ST(2,i,k).counts(1) + ST(2,i,k).counts(2);
        fprintf(' %5d (%3.0f%%) |', g, 100*g/(2*N_seq));
    end
    fprintf('\n');
end

if exist('OCTAVE_VERSION', 'builtin'), return, end   % (plots below need MATLAB)

%% Figure: the four setups in calm air at the aft CG limit
fg = figure('Name', 'Landing', 'Position', [80 60 1000 860]);
tl = tiledlayout(fg, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for i = 1:numel(K)
    r = R(c,i,1);  Vg = K(i).V_app*cos(K(i).z(3));  sk = K(i).V_app*sin(-K(i).z(3));
    xs = r.x(end) + r.slide;                            % where it stops
    xf = r.x(end) - r.flare_len;                        % where the flare started
    plot(ax, [xf - (h_obst - K(i).h_flare)*Vg/sk, xf] - xs, [h_obst, K(i).h_flare], '--', 'Color', K(i).color, 'LineWidth', 1.2, 'HandleVisibility', 'off');
    m = r.x >= xf;
    plot(ax, [r.x(m); xs] - xs, [r.h(m); 0], 'Color', K(i).color, 'LineWidth', 1.8, ...
         'DisplayName', sprintf('%s: %.0f m', K(i).name, S(i,1)));
end
yline(ax, h_obst, ':', sprintf('%d m tree line', h_obst), 'HandleVisibility', 'off');
ylim(ax, [0 h_obst + 3]);
xlabel(ax, 'Distance before the plane stops [m]');  ylabel(ax, 'Height [m]');
title(ax, 'From clearing the trees to stopped (dashed = motor-off descent, solid = flare and slide)');
lgd = legend(ax, 'Orientation', 'horizontal');  lgd.Layout.Tile = 'south';
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for i = 1:numel(K)
    r = R(c,i,1);
    plot(ax, r.t - r.t(end), r.V, 'Color', K(i).color, 'LineWidth', 1.4, 'HandleVisibility', 'off');
end
xlim(ax, [-8 0]);  ylabel(ax, 'Airspeed [m/s]');  title(ax, 'Airspeed over the last 8 s (airbrakes alone come in fastest)');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for i = 1:numel(K)
    r = R(c,i,1);
    plot(ax, r.t - r.t(end), -r.hd, 'Color', K(i).color, 'LineWidth', 1.4, 'HandleVisibility', 'off');
end
yline(ax, 1.0, '--', 'Touchdown limit (1 m/s)', 'HandleVisibility', 'off');
xlim(ax, [-8 0]);  ylim(ax, [-0.5 2]);  ylabel(ax, 'Sink rate [m/s]');  title(ax, 'Sink rate (the flare cuts it before touchdown)');
ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');
for i = 1:numel(K)
    r = R(c,i,1);
    plot(ax, r.t - r.t(end), rad2deg(K(i).a_st) - r.alpha, 'Color', K(i).color, 'LineWidth', 1.4, 'HandleVisibility', 'off');
end
yline(ax, 1.0, '--', 'Minimum allowed (1 deg)', 'HandleVisibility', 'off');
xlim(ax, [-8 0]);  ylim(ax, [0 12]);  ylabel(ax, 'Margin to stall [deg]');  xlabel(ax, 'Time before touchdown [s]');
title(ax, 'Margin to the stall angle (the flare spends it)');
title(tl, {'FireHawk landing: open ground needed with flaps and airbrakes', ...
           sprintf('Nonlinear model, calm air, %s. Flaps and airbrakes are assumed, not confirmed', CG(c).name)}, 'FontWeight', 'bold');
firehawk_savefig(fg, 'landing');
fprintf('\nSaved to graphs/: landing.png (+ PDF copy)\n');

%% Local functions
function z = glide_trim(fh, V)
% Steady motor-off glide at airspeed V: solve for [alpha; elevator; flight-path angle].
z = [fh.alpha0L + (fh.mass*9.81/(0.5*fh.rho*V^2*fh.aero.S) - fh.flap*fh.flap_dCL - fh.brake*fh.brake_dCL)/fh.aero.CLa; 0; -0.08];
for it = 1:40
    F = glide_res(z, V, fh);  J = zeros(3);
    for j = 1:3
        dz = zeros(3,1);  dz(j) = 1e-6;
        J(:,j) = (glide_res(z + dz, V, fh) - F)/1e-6;
    end
    st = J\F;  st = st/max(1, max(abs(st))/0.1);
    z = z - st;
    if norm(F) < 1e-11, break, end
end
end

function F = glide_res(z, V, fh)
x  = [V; z(1); 0; z(1) + z(3); 0; 0; 10];              % prop stopped (10 rad/s is the model's floor)
xd = firehawk_eom(x, z(2), 0, fh);
F  = [xd(1); xd(2)*V; xd(3)];
end

function r = fly_landing(f, h0, V_app, headwind, W20, seed, a_st)
% One landing. Airframe at 1 ms (RK4), autopilot at 50 Hz with one-sample delay, X20MG-class servo.
% Approach: TECS follows a descending height demand.
% Flare: starts below f.land.h_flare, or earlier if the ground is under f.land.t_flare seconds
% away at the current sink rate. Throttle off. Sink demand = sink_td + height/T_exp, and pitch
% is raised on the sink-rate error (P + slow I), never closer to stall than f.land.a_margin.
dt = 0.001;  Tmax = 60;  n = round(Tmax/dt);  k_ctrl = round(f.Ts/dt);  Ld = f.land;
db = deg2rad(0.1);  slop = deg2rad(0.15);  tau = f.tau_servo;
f.ge_on = 1;  f.h_gnd = 0;
x = f.trim.x0;  x(5) = h0;  de0 = f.trim.de;
u_cmd = de0;  u_next = de0;  arm = de0;  surf = de0;  integ = 0;  thr = f.trim.thr;  th_ref = f.trim.theta;
ilim = f.int_lim/max(f.Ki, eps);
if W20 > 0
    G = firehawk_gust(f, W20, Tmax, seed, 10, 2);      % turbulence for about 10 m above the ground
else
    G = [];
end
nl = floor(n/10);
r = struct('t', zeros(nl,1), 'h', zeros(nl,1), 'x', zeros(nl,1), 'V', zeros(nl,1), 'alpha', zeros(nl,1), ...
           'hd', zeros(nl,1), 'theta', zeros(nl,1), 'landed', false, 'lost', false);
clear firehawk_tecs
j = 0;  flare = false;  x_flare = NaN;  V_min_app = Inf;  th_fl = th_ref;  fl_i = 0;  hdf = -Ld.sink_app;  sink0 = Ld.sink_app;
for i = 1:n
    t = (i-1)*dt;
    if isempty(G)
        wind = [-headwind; 0; 0; 0; 0];
    else
        kg = min(floor(t/G.dt) + 1, numel(G.t) - 1);  s = t - G.t(kg);
        wind = [G.Wx(kg) + G.Wxd(kg)*s - headwind; G.Wh(kg) + G.Whd(kg)*s; G.Wxd(kg); G.Whd(kg); ...
                G.qg(kg) + (G.qg(kg+1) - G.qg(kg))*s/G.dt];
        % Vertical gusts are scaled by (height/10 m)^(1/3) near the ground (Hunt & Graham 1978).
        kz = min(max(x(5) + f.ge_zw, 0)/10, 1)^(1/3);
        wind([2 4 5]) = kz*wind([2 4 5]);
    end
    if mod(i-1, k_ctrl) == 0                           % autopilot step (50 Hz)
        u_cmd = u_next;
        hd  = x(1)*sin(x(4) - x(2)) + wind(2);         % climb rate (negative = sinking)
        hdf = hdf + (hd - hdf)*f.Ts/Ld.tau_hd;         % smoothed: gusts make the raw reading jumpy
        if ~flare && x(5) <= max(Ld.h_flare, min(-hdf*Ld.t_flare, Ld.h_fl_max))
            flare = true;  x_flare = x(6);  th_fl = th_ref;  fl_i = 0;  sink0 = max(-hdf, Ld.sink_td);
        end
        if ~flare
            [th_ref, thr_c] = firehawk_tecs(h0 - Ld.sink_app*t, V_app, x, f);
            thr = min(max(thr_c, 0), 1);
            V_min_app = min(V_min_app, x(1));
        else
            thr = 0;                                   % motor off
            sink_c = min(Ld.sink_td + max(x(5), 0)/Ld.T_exp, sink0);   % sink rate asked for: eases off as the ground comes up
            es = -sink_c - hdf;                        % + when sinking faster than wanted -> raise the nose
            safe = x(2) < a_st - Ld.a_margin;          % stall protection: stop raising the nose near stall
            if safe || es < 0, fl_i = max(fl_i + Ld.Kf_i*es*f.Ts, 0); end
            th_new = max(th_fl + Ld.Kf_p*es + fl_i, th_fl);   % the flare never lowers the nose below where it started
            if ~safe, th_new = min(th_new, th_ref); end
            th_ref = th_ref + min(max(th_new - th_ref, -Ld.th_rate*f.Ts), Ld.th_rate*f.Ts);
        end
        e = th_ref - x(4);
        integ = min(max(integ + e*f.Ts, -ilim), ilim);
        u = de0 + firehawk_gain_scale(x(1), f)*(f.Kp*e + f.Ki*integ - f.Kq*x(3));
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
    if mod(i, 10) == 0 || x(5) <= 0
        j = j + 1;
        r.t(j) = t + dt;  r.h(j) = x(5);  r.x(j) = x(6);  r.V(j) = x(1);  r.alpha(j) = rad2deg(x(2));
        r.hd(j) = k1(5);  r.theta(j) = rad2deg(x(4));
    end
    if abs(x(4)) > deg2rad(60) || x(1) < 5             % tumbling or stopped flying: lost control
        r.lost = true;
        break
    end
    if x(5) <= 0                                       % touchdown
        r.landed = true;
        r.V_td = x(1);  r.Vg_td = k1(6);  r.sink_td = -k1(5);  r.th_td = rad2deg(x(4));
        r.flare_len = x(6) - x_flare;
        break
    end
end
r.t = r.t(1:j);  r.h = r.h(1:j);  r.x = r.x(1:j);  r.V = r.V(1:j);  r.alpha = r.alpha(1:j);  r.hd = r.hd(1:j);  r.theta = r.theta(1:j);
r.a_max = max(r.alpha);  r.V_min = min(r.V);  r.V_min_app = V_min_app;
if ~r.landed
    r.V_td = NaN;  r.Vg_td = 0;  r.sink_td = NaN;  r.th_td = NaN;  r.flare_len = NaN;
end
end
