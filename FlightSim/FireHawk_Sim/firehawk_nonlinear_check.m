%% firehawk_nonlinear_check.m
% 1. Trim at cruise
% 2. Propulsion efficiency (APC data + motor model vs the assumed efficiencies)
% 3. Trim across speeds (elevator, throttle, Wh/km)
% 4. Performance (static thrust, climb rate, top speed)
% 5. Linearize the nonlinear model and compare poles with firehawk_plant
% 6. Fly the nonlinear Simulink model against the linear one

clear fh; firehawk_params;
tr = fh.trim;

%% 1. Trim at cruise
fprintf('\n=== 1. Trim at %.0f m/s (level flight) ===\n', fh.V);
fprintf('Converged in %d iterations, residual %.1e   %s\n', tr.iterations, tr.residual, okstr(tr.ok));
fprintf('Angle of attack = pitch  %6.2f deg\n', rad2deg(tr.alpha));
fprintf('Elevator                 %6.2f deg   (+ = nose-up)\n', rad2deg(tr.de));
fprintf('Throttle                 %6.1f %%\n', 100*tr.thr);
fprintf('Prop speed               %6.0f rpm\n', tr.rpm);
fprintf('Thrust (= drag)          %6.2f N\n', tr.thrust);
fprintf('Battery power, propulsion %5.1f W  (+ %.1f W avionics = %.1f W)\n', ...
        tr.P_batt, fh.P_avionics, tr.P_batt + fh.P_avionics);

%% 2. Propulsion efficiency, from the model
[~, aux] = firehawk_eom(tr.x0, tr.de, tr.thr, fh);
Pshaft = aux(6);  Pmotor = aux(2)*fh.eta_esc;
fprintf('\n=== 2. Propulsion efficiency at cruise ===\n');
fprintf('%-10s %8s %14s\n', '', 'Model', 'Assumed');
fprintf('%-10s %8.3f %14.3f\n', 'Prop',  tr.thrust*fh.V/Pshaft, fh.eta_prop);
fprintf('%-10s %8.3f %14.3f\n', 'Motor', Pshaft/Pmotor,         fh.eta_motor);
fprintf('%-10s %8.3f %14.3f\n', 'ESC',   fh.eta_esc,             fh.eta_esc);
fprintf('%-10s %8.3f %14.3f\n', 'Overall', tr.thrust*fh.V/aux(2), fh.eta_total);

%% 3. Trim across speeds
%  Wh/km = battery energy used per km flown (propulsion + avionics). Lowest = best range.
fprintf('\n=== 3. Trim vs airspeed ===\n');
fprintf('%6s %9s %10s %10s %8s %10s %8s\n', 'V', 'alpha', 'elevator', 'throttle', 'rpm', 'P_batt', 'Wh/km');
Vlist = 12:22;  trims = cell(size(Vlist));  whkm = zeros(size(Vlist));
for i = 1:numel(Vlist)
    t = firehawk_trim(fh, Vlist(i));  trims{i} = t;
    whkm(i) = (t.P_batt + fh.P_avionics)/(3.6*Vlist(i));
    fprintf('%6.0f %8.2f° %9.2f° %9.1f%% %8.0f %8.1f W %8.2f %s\n', Vlist(i), rad2deg(t.alpha), ...
            rad2deg(t.de), 100*t.thr, t.rpm, t.P_batt, whkm(i), okstr(t.ok));
end
[~, ib] = min(whkm);
fprintf('Best range speed: about %g m/s (%.2f Wh/km, vs %.2f at the %g m/s cruise)\n', ...
        Vlist(ib), whkm(ib), (fh.trim.P_batt + fh.P_avionics)/(3.6*fh.V), fh.V);
f1 = figure('Name', 'Trim vs airspeed', 'Position', [100 100 900 680]);
tl1 = tiledlayout(f1, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile(tl1); plot(Vlist, cellfun(@(t) rad2deg(t.de), trims), 'o-', 'LineWidth', 1.6); grid on;
ylabel('Elevator [deg, + = nose up]');
title('Elevator for level flight: slower needs more NOSE-DOWN elevator (the mark of an unstable aircraft)');
nexttile(tl1); plot(Vlist, cellfun(@(t) 100*t.thr, trims), 'o-', 'LineWidth', 1.6); grid on;
ylabel('Throttle [%]'); title('Throttle for level flight');
nexttile(tl1); plot(Vlist, whkm, 'o-', 'LineWidth', 1.6); grid on;
xline(fh.V, '-.', 'Cruise');
ylabel('Battery energy [Wh/km]'); xlabel('Airspeed [m/s]');
title('Battery energy used per km (propulsion + avionics): lowest point = best range');
title(tl1, {'FireHawk level-flight trim vs. airspeed', ...
            sprintf('Nonlinear model: APC %dx%dE propeller data, %d Kv motor, %.2f kg', ...
                    fh.prop_D_in, fh.prop_P_in, fh.motor_kv, fh.mass)}, 'FontWeight', 'bold');
firehawk_savefig(f1, 'trim_vs_airspeed');

%% 4. Performance at full throttle
fprintf('\n=== 4. Performance at full throttle (battery at %.1f V) ===\n', fh.V_bus);
[T0, rpm0, I0] = full_thrust(fh, 0);
fprintf('Static thrust            %6.1f N  (%.2f kgf, thrust/weight %.2f)\n', T0, T0/9.81, T0/(fh.mass*9.81));
fprintf('  at %.0f rpm, motor current %.1f A\n', rpm0, I0);
for V = [16 18]
    fprintf('Max climb rate at %2d m/s %5.2f m/s\n', V, (full_thrust(fh, V) - drag_level(fh, V))*V/(fh.mass*9.81));
end
Vmax = fzero(@(V) full_thrust(fh, V) - drag_level(fh, V), [18 40]);
fprintf('Top speed (level)        %6.1f m/s\n', Vmax);

%% 5. Linearize the nonlinear model and compare with the linear model
f0 = firehawk_eom(tr.x0, tr.de, tr.thr, fh);
Anl = zeros(7);
for j = 1:7
    dx = zeros(7,1); dx(j) = 1e-6*max(1, abs(tr.x0(j)));
    Anl(:,j) = (firehawk_eom(tr.x0+dx, tr.de, tr.thr, fh) - firehawk_eom(tr.x0-dx, tr.de, tr.thr, fh))/(2*dx(j));
end
keep = [1 2 3 4 7];                      % V, alpha, q, theta, prop speed (h and x don't feed back)
fprintf('\n=== 5. Poles: linear model vs nonlinear model linearized at trim ===\n');
fprintf('Trim check: largest state derivative %.1e (should be ~0)\n', max(abs(f0([1:4 7]))));
fprintf('Linear (firehawk_plant):  %s\n', mat2str(sort(eig(fh.A_sp)).', 3));
fprintf('Nonlinear, linearized:    %s\n', mat2str(sort(eig(Anl(keep,keep))).', 3));
fprintf('Speed damping X_u:   linear %.3f   nonlinear %.3f   (prop thrust falls as speed rises)\n', ...
        fh.A_sp(1,1), Anl(1,1));

%% 6. Fly the nonlinear model (and the linear one, if built) with the same inputs
mdl = 'FireHawk_Nonlinear';
if ~exist([mdl '.slx'], 'file') && exist('FireHawk_Nonlinear_ref.slx', 'file')
    mdl = 'FireHawk_Nonlinear_ref';
end
if exist([mdl '.slx'], 'file')
    out = sim(mdl);
    if ~any(strcmp(out.who, 'nl_out'))
        error(['%s did not log a variable called nl_out. It logged: %s\n' ...
               'Open its To Workspace block and set Variable name = nl_out ' ...
               'and run again.'], mdl, strjoin(out.who, ', '));
    end
    y = out.get('nl_out');
    t = y.time;  d = y.signals.values;          % theta_ref theta de alpha [deg], V [m/s], h [m]
    dth = d(:,2) - rad2deg(tr.theta);
    fprintf('\n=== 6. Nonlinear simulation (%s) ===\n', mdl);
    pk(t, dth, [1 6],  'Step peak');
    pk(t, dth, [6 12], 'Disturbance peak');
    fprintf('Airspeed: start %.1f, lowest %.1f, end %.1f m/s (stall ~%.1f)\n', d(1,5), min(d(:,5)), d(end,5), ...
            sqrt(2*fh.mass*9.81/(fh.rho*fh.aero.S*fh.CLmax)));
    fprintf('Height gained            %.1f m\n', d(end,6));
    a_st = rad2deg(fh.alpha0L + fh.CLmax/fh.aero.CLa);
    [amax, ia] = max(d(:,4));
    if amax > a_st
        fprintf('STALLED: angle of attack passed %.1f deg at %.2f s (peak %.1f deg)\n', a_st, t(find(d(:,4) > a_st, 1)), amax);
    else
        fprintf('No stall: peak angle of attack %.1f deg (stalls at %.1f deg)\n', amax, a_st);
    end

    f2 = figure('Name', 'Nonlinear vs linear', 'Position', [140 140 900 680]);
    tl = tiledlayout(f2, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    nexttile(tl); plot(t, dth, 'LineWidth', 1.6); hold on; grid on;
    lin = 'FireHawk_PitchLoop_v2';               % v2 has its own servo block and airspeed gain scaling
    if ~exist([lin '.slx'], 'file'), lin = 'FireHawk_PitchLoop'; end
    if exist([lin '.slx'], 'file')
        outL = sim(lin);
        yl = outL.get('fh_out');
        plot(yl.time, yl.signals.values(:,2), '--', 'LineWidth', 1.3);
        legend('Nonlinear model', 'Linear design model', 'Location', 'southeast');
    end
    ylabel('Pitch change [deg]');
    nexttile(tl); plot(t, d(:,5), 'LineWidth', 1.6); grid on; ylabel('Airspeed [m/s]');
    nexttile(tl); plot(t, d(:,6), 'LineWidth', 1.6); grid on; ylabel('Height gained [m]'); xlabel('Time [s]');
    title(tl, {'FireHawk pitch response: nonlinear model vs. linear design model', ...
               '5° pitch-up command at 1 s, 2° elevator disturbance at 6 s, throttle fixed at cruise'}, ...
          'FontWeight', 'bold');
    firehawk_savefig(f2, 'nonlinear_vs_linear');
else
    fprintf('\nBuild FireHawk_Nonlinear.slx to run the time-domain comparison.\n');
end

%% Local functions
function [T, rpm, Im] = full_thrust(fh, V)
% Thrust at full throttle and airspeed V: find the prop speed where motor
% torque = prop torque (prop acceleration = 0). V = 0 is evaluated at 1 m/s.
x6 = [max(V,1); 0; 0; 0; 0; 0];
w  = fzero(@(w) prop_accel(fh, x6, w), [100 2000]);
[~, aux] = firehawk_eom([x6; w], 0, 1, fh);
T = aux(1); rpm = aux(3); Im = aux(5);
end

function a = prop_accel(fh, x6, w)
xd = firehawk_eom([x6; w], 0, 1, fh);
a  = xd(7);
end

function D = drag_level(fh, V)
CL = fh.mass*9.81/(0.5*fh.rho*V^2*fh.aero.S);
D  = 0.5*fh.rho*V^2*fh.aero.S*(fh.CD0 + fh.aero.k*CL^2);
end

function pk(t, y, win, name)
m = t >= win(1) & t < win(2);  [v, i] = max(y(m));  tt = t(m);
fprintf('%-24s %.2f deg at %.2f s\n', name, v, tt(i));
end

function s = okstr(b)
if b, s = 'OK'; else, s = 'CHECK'; end
end
