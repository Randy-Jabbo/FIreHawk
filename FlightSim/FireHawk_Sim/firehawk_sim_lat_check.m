%% firehawk_sim_lat_check.m
% Runs FireHawk_Lateral.slx through a 30 deg bank command and prints the same numbers
% as section 7 of firehawk_lat_report, for comparison.

clear fh; firehawk_params;
mdl = 'FireHawk_Lateral';
if ~exist([mdl '.slx'], 'file')
    fprintf('\n%s.slx not found: build it first, then run this again.\n', mdl);
    return
end
fprintf('\n=== Simulink (%s): bank command 0 -> 30 deg at %.0f m/s ===\n', mdl, fh.V);
fprintf('%-18s | %10s | %10s | %12s | %12s | %s\n', '', '90% time s', 'Overshoot', 'Max sideslip', 'Max aileron', 'Final bank');
nm = {'With yaw damper', 'No yaw damper'};
for k = 1:2
    f = fh;
    if k == 2, f.Kr_yaw = 0; end
    in  = Simulink.SimulationInput(mdl);
    in  = in.setVariable('fh', f);                      % overrides fh for this run only
    in  = in.setModelParameter('StopTime', '8');
    out = sim(in);
    if ~any(strcmp(out.who, 'lat_out'))
        error('%s did not log lat_out. It logged: %s', mdl, strjoin(out.who, ', '));
    end
    y = out.get('lat_out');  t = y.time;  d = y.signals.values;     % beta p r phi da dr, all in deg
    if size(d, 2) ~= 6
        error('lat_out should have 6 columns (beta p r phi da dr). It has %d.', size(d, 2));
    end
    i90 = find(d(:,4) >= 27, 1);
    fprintf('%-18s | %10.2f | %9.1f%% | %10.1f deg | %10.1f deg | %.1f deg\n', nm{k}, t(i90) - 1, ...
            100*max(0, max(d(:,4))/30 - 1), max(abs(d(:,1))), max(abs(d(:,5))), d(end,4));
end
fprintf('(Compare with section 7 of firehawk_lat_report: should agree to about 0.01 s and 0.1 deg.)\n');
