%% firehawk_power.m
% Power and endurance: drag polar -> power to fly -> efficiencies -> + avionics
% -> battery energy -> flight time. Then flies the mission in FireHawk_Power.slx if it exists.

clear fh; firehawk_params;
a = fh.aero;

%% 1. Cruise power breakdown at fh.V
[Pt, Pp] = flight_power(fh, fh.V, fh.mass, 0);
Pi = Pp(2); Pp = Pp(1);
CL = fh.mg / (0.5*fh.rho*fh.V^2*a.S);
fprintf('\n=== 1. Cruise at %.0f m/s, mass %.2f kg ===\n', fh.V, fh.mass);
fprintf('Lift coefficient CL       %6.3f\n', CL);
fprintf('Drag                      %6.2f N   (L/D = %.1f)\n', (Pp+Pi)/fh.V, fh.mg/((Pp+Pi)/fh.V));
fprintf('Parasite power            %6.1f W\n', Pp);
fprintf('Induced power             %6.1f W\n', Pi);
fprintf('Power to fly (thrust x V) %6.1f W\n', Pp+Pi);
fprintf('Propulsion efficiency     %6.3f   (prop %.2f x motor %.2f x ESC %.2f)\n', ...
        fh.eta_total, fh.eta_prop, fh.eta_motor, fh.eta_esc);
fprintf('Propulsion, from battery  %6.1f W\n', (Pp+Pi)/fh.eta_total);
fprintf('Avionics                  %6.1f W\n', fh.P_avionics);
fprintf('TOTAL from battery        %6.1f W   (~%.1f A at %.1f V)\n', Pt, Pt/fh.V_bus, fh.V_bus);
%  Cross-check with the prop + motor model (APC prop data, DC motor model)
Pt6 = fh.trim.P_batt + fh.P_avionics;
fprintf('Cross-check, prop + motor model: %.1f W propulsion (efficiency %.3f), %.1f W total.\n', ...
        fh.trim.P_batt, fh.trim.thrust*fh.V/fh.trim.P_batt, Pt6);
fprintf('  The %.3f above is the cautious estimate: endurance below is a lower bound.\n', fh.eta_total);

%% 2. Power-required curve
Vs   = sqrt(2*fh.mg/(fh.rho*a.S*fh.CLmax));     % stall speed
V    = linspace(6, 30, 481);                    % starts below stall so the minimums are found
Paer = fh.P_par*V.^3 + fh.P_ind./V;
[~, i1] = min(Paer);          V_minP = V(i1);   % best endurance (least power)
[~, i2] = min(Paer./V);       V_minD = V(i2);   % best range (least drag)
fprintf('\n=== 2. Speeds ===\n');
fprintf('Stall (CLmax %.2f)        %5.1f m/s\n', fh.CLmax, Vs);
fprintf('Least power (endurance)   %5.1f m/s %s\n', V_minP, below(V_minP, 1.2*Vs));
fprintf('Least drag  (range)       %5.1f m/s %s\n', V_minD, below(V_minD, 1.2*Vs));
fprintf('Cruise                    %5.1f m/s  (%.2f x stall)\n', fh.V, fh.V/Vs);

f1 = figure('Name', 'Power required', 'Position', [100 100 900 560]);
plot(V, Paer, 'LineWidth', 1.8); hold on; grid on;
plot(V, fh.P_par*V.^3, '--', 'LineWidth', 1.1);
plot(V, fh.P_ind./V, '--', 'LineWidth', 1.1);
plot(V, Paer/fh.eta_total + fh.P_avionics, 'LineWidth', 1.8);
xline(Vs, ':', 'Stall speed', 'HandleVisibility', 'off');
xline(fh.V, '-.', 'Cruise', 'HandleVisibility', 'off');
xlim([8 30]); ylim([0 300]);
legend('Aerodynamic power needed to fly', 'Part from parasite drag (grows with speed)', ...
       'Part from lift-induced drag (grows as it slows)', ...
       'Total drawn from the battery (propulsion losses + avionics)', ...
       'Location', 'southoutside', 'NumColumns', 2);      % below the plot, so it can't hide the line labels
xlabel('Airspeed [m/s]'); ylabel('Power [W]');
title({'FireHawk power required for level flight', ...
       sprintf('%.2f kg aircraft, propulsion efficiency %.0f%% (estimate), avionics %.0f W', ...
               fh.mass, 100*fh.eta_total, fh.P_avionics)});
firehawk_savefig(f1, 'power_required');

%% 3. Endurance at constant cruise
E = usable_Wh(fh, fh.batt_Ah);
fprintf('\n=== 3. Endurance at constant %.0f m/s ===\n', fh.V);
fprintf('Usable energy (100%% -> %.0f%% SOC)  %6.1f Wh\n', 100*fh.soc_min, E);
fprintf('Endurance                          %6.1f min   (%.1f min with the prop + motor model)\n', ...
        60*E/Pt, 60*E/Pt6);

%% 4. Battery size sweep (same chemistry, mass scales with capacity)
%  A lighter battery moves the CG forward, so it has to be re-placed to hold fh.x_cg.
need = fh.mis_end/60;
if ~isfinite(need), need = 45; end
fprintf('\n=== 4. Battery size sweep (cruise at %.0f m/s, need %.0f min to %.0f%% SOC) ===\n', ...
        fh.V, need, 100*fh.soc_min);
fprintf('%6s %9s %9s %9s %10s %6s\n', 'Ah', 'Pack[g]', 'Plane[kg]', 'Stall', 'Endur[min]', 'OK');
Ah_list = [4 5 6 8 10 12 14 16];
T = zeros(size(Ah_list));
for j = 1:numel(Ah_list)
    Ah = Ah_list(j);
    m  = fh.mass - fh.batt_mass + Ah*fh.batt_g_per_Ah/1000;
    T(j) = 60*usable_Wh(fh, Ah) / flight_power(fh, fh.V, m, 0);
    fprintf('%6.0f %9.0f %9.2f %7.1f %10.0f %6s\n', Ah, Ah*fh.batt_g_per_Ah, m, ...
            sqrt(2*m*9.81/(fh.rho*a.S*fh.CLmax)), T(j), yn(T(j) >= need));
end
f2 = figure('Name', 'Battery sizing', 'Position', [140 140 900 520]);
plot(Ah_list, T, 'o-', 'LineWidth', 1.8); grid on; hold on;
plot(fh.batt_Ah, 60*E/Pt, 'p', 'MarkerSize', 16, 'LineWidth', 1.6);
yline(need, '--', sprintf('%.0f min mission requirement', need), 'HandleVisibility', 'off');
xlabel('Battery capacity, 6S LiPo [Ah]'); ylabel(sprintf('Flight time down to %.0f%% charge [min]', 100*fh.soc_min));
legend('Flight time', sprintf('Selected battery (%.0f Ah)', fh.batt_Ah), 'Location', 'northwest');
title({sprintf('FireHawk flight time vs. battery size (cruise at %.0f m/s)', fh.V), ...
       'A bigger battery also makes the aircraft heavier: that is included.'});
firehawk_savefig(f2, 'battery_sizing');

%% 5. Fly the mission in Simulink (if the model has been built)
mdl = 'FireHawk_Power';                         % main model
if ~exist([mdl '.slx'], 'file') && exist('FireHawk_Power_ref.slx', 'file')
    mdl = 'FireHawk_Power_ref';                 % fall back to the reference model
end
if exist([mdl '.slx'], 'file')
    out = sim(mdl);
    y = out.get('pw_out');                 % columns: P [W], I [A], V [V], SOC [%], Wh
    t = y.time/60; d = y.signals.values;
    fprintf('\n=== 5. Mission simulation (%s) ===\n', mdl);
    fprintf('Flight time               %6.1f min\n', t(end));
    fprintf('Peak power / current      %6.0f W / %.1f A   (ESC limit %d A)\n', max(d(:,1)), max(d(:,2)), fh.esc_Imax);
    fprintf('Voltage start / end       %6.2f / %.2f V\n', d(1,3), d(end,3));
    fprintf('SOC at landing            %6.1f %%\n', d(end,4));
    fprintf('Energy used               %6.1f Wh\n', d(end,5));
    f3 = figure('Name', 'Mission', 'Position', [180 180 900 640]);
    tl = tiledlayout(f3, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    nexttile(tl); plot(t, d(:,1), 'LineWidth', 1.5); grid on; ylabel('Battery power [W]');
    nexttile(tl); plot(t, d(:,3), 'LineWidth', 1.5); grid on; ylabel('Battery voltage [V]');
    nexttile(tl); plot(t, d(:,4), 'LineWidth', 1.5); grid on; ylabel('Battery charge [%]');
    yline(100*fh.soc_min, '--', sprintf('Reserve (%.0f%%)', 100*fh.soc_min)); xlabel('Time [min]');
    title(tl, {'FireHawk mission simulation: climb, survey, descend', ...
               sprintf('%.0f min flight, %.0f Ah 6S battery, lands with %.0f%% charge', t(end), fh.batt_Ah, d(end,4))}, ...
          'FontWeight', 'bold');
    firehawk_savefig(f3, 'mission_power');
else
    fprintf('\nBuild FireHawk_Power.slx to fly the mission.\n');
end

%% Local functions
function [Ptot, parts] = flight_power(fh, V, m, climb)
% Battery power [W] to fly at airspeed V [m/s] with mass m [kg] and climb rate [m/s].
k    = 1/(pi*fh.e*fh.aero.AR);
Ppar = 0.5*fh.rho*fh.aero.S*fh.CD0*V^3;
Pind = 2*k*(m*9.81)^2/(fh.rho*fh.aero.S*V);
Paer = max(Ppar + Pind + m*9.81*climb, 0);      % motor can't recover energy in descent
Ptot = Paer/fh.eta_total + fh.P_avionics;
parts = [Ppar Pind];
end

function E = usable_Wh(fh, Ah)
% Energy [Wh] from full down to soc_min, using the open-circuit voltage curve.
s = linspace(fh.soc_min, 1, 200);
E = fh.batt_cells * Ah * trapz(s, interp1(fh.soc_bp, fh.ocv_cell, s));
end

function s = below(Vx, Vlim)
if Vx < Vlim, s = '(too close to stall to use)'; else, s = ''; end
end

function s = yn(b)
if b, s = 'yes'; else, s = 'NO'; end
end
