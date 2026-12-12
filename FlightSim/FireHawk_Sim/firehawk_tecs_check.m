%% firehawk_tecs_check.m
% 1. Pitch-loop margins on the nonlinear model (trim + linearize at every speed and CG,
%    gains scaled with airspeed, last CG case is the aft limit).
% 2. Four TECS scenarios on FireHawk_TECS.slx:
%    S1 climb 20 m, S2 slow to 16 m/s, S3 ask for 12 m/s (below the limit),
%    S4 ask for 60 m at 4 m/s (more climb than the motor has)

clear fh; firehawk_params;
a0 = fh.aero;

%% 1. Inner loop on the nonlinear model
fprintf('\n=== 1. Inner pitch loop on the nonlinear model (trim + linearize, gains scaled with airspeed) ===\n');
fprintf('%-24s %8s %10s %10s %7s %7s %6s\n', 'Case', 'PM[deg]', 'GMlow[dB]', 'GMhigh[dB]', 'de_trim', 'thr', 'Pass');
nfail = 0;
for V = [13 15 18 22 25]
    for SMt = [0.05 -0.02 fh.SM_target fh.SM_aft]
        f = fh;  f.V = V;  f.x_cg = a0.x_np - SMt*a0.cbar;
        s = firehawk_gain_scale(V, fh);  f.Kp = s*fh.Kp;  f.Ki = s*fh.Ki;  f.Kq = s*fh.Kq;
        [f.A_sp, f.B_sp, f.aero] = firehawk_plant(f);
        t = firehawk_trim(f, V);
        [A5, B5] = linearize5(f, t);
        r = margins5(f, A5, B5);
        ok = r.stable && r.PM >= f.PM_req && abs(r.GMlow) >= f.GM_req && r.GMhigh >= f.GM_req;
        nfail = nfail + ~ok;
        fprintf('V=%2d m/s, SM=%+4.0f%% MAC %8.1f %10.1f %10.1f %6.2f° %6.1f%% %6s\n', V, 100*SMt, ...
                r.PM, r.GMlow, r.GMhigh, rad2deg(t.de), 100*t.thr, passstr(ok));
    end
end
fprintf('%d of 20 cases fail.\n', nfail);

%% 2. Energy controller scenarios
mdl = 'FireHawk_TECS';
if ~exist([mdl '.slx'], 'file') && exist('FireHawk_TECS_ref.slx', 'file')
    mdl = 'FireHawk_TECS_ref';
end
if ~exist([mdl '.slx'], 'file')
    fprintf('\nBuild FireHawk_TECS.slx to fly the scenarios.\n');
    return
end
a_st = rad2deg(fh.alpha0L + fh.CLmax/fh.aero.CLa);
S = struct('name', {'S1 climb 20 m', 'S2 slow to 16 m/s', 'S3 ask for 12 m/s', 'S4 ask 60 m at 4 m/s'}, ...
           'h', {20, 0, 0, 60}, 'V', {18, 16, 12, 18}, 'climb', {2, 2, 2, 4}, 'T', {40, 40, 40, 60}, ...
           'title', {'Scenario 1: climb 20 m while holding 18 m/s', ...
                     'Scenario 2: slow down from 18 to 16 m/s while holding height', ...
                     'Scenario 3: 12 m/s commanded, below the 16 m/s limit (must be refused)', ...
                     'Scenario 4: climb 60 m at 4 m/s (close to the motor''s limit)'});
fprintf('\n=== 2. Energy controller scenarios (%s) ===\n', mdl);
for k = 1:numel(S)
    f = fh;
    f.cmd_h = S(k).h;  f.cmd_V = S(k).V;  f.tecs.climb = S(k).climb;  f.Tstop_tecs = S(k).T;
    in  = Simulink.SimulationInput(mdl);
    in  = in.setVariable('fh', f);          % overrides fh for this run only
    out = sim(in);
    if ~any(strcmp(out.who, 'tecs_out'))
        error('%s did not log tecs_out. It logged: %s', mdl, strjoin(out.who, ', '));
    end
    y  = out.get('tecs_out');  t = y.time;  d = y.signals.values;  % th_cmd th de alpha [deg], V, h, thr
    v  = out.get('tecs_info').signals.values;   % logged as 5x1xN (column signal)
    if ndims(v) == 3, v = squeeze(v).'; end     % -> N x 5
    us = v(:,3);                                % underspeed flag
    fprintf('\n%s\n', S(k).name);
    fprintf('  Airspeed  min %.2f  max %.2f  end %.2f m/s   (limit %.0f)\n', min(d(:,5)), max(d(:,5)), d(end,5), fh.tecs.Vmin);
    fprintf('  Height    max %.1f  end %.2f m\n', max(d(:,6)), d(end,6));
    fprintf('  Throttle  min %.2f  max %.2f\n', min(d(:,7)), max(d(:,7)));
    fprintf('  Peak angle of attack %.1f deg (stall %.1f)   underspeed mode: %s\n', max(d(:,4)), a_st, yn(any(us > 0.5)));
    if S(k).h > 0
        i = find(d(:,6) >= 0.95*S(k).h, 1);
        if ~isempty(i), fprintf('  Reaches 95%% of height at %.1f s\n', t(i)); end
    end
    fg = figure('Name', S(k).name, 'Position', [60+40*k 60+30*k 900 760]);
    tl = tiledlayout(fg, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    nexttile(tl); plot(t, d(:,6), 'LineWidth', 1.6); hold on; grid on;
    plot(t, S(k).h*(t >= fh.cmd_t), '--', 'LineWidth', 1.2);
    ylabel('Height [m]'); legend('Height', 'Height command', 'Location', 'southeast');
    nexttile(tl); plot(t, d(:,5), 'LineWidth', 1.6); hold on; grid on;
    plot(t, fh.V + (S(k).V - fh.V)*(t >= fh.cmd_t), '--', 'LineWidth', 1.2);
    yline(fh.tecs.Vmin, ':', 'Minimum allowed airspeed', 'LabelVerticalAlignment', 'bottom', ...
          'LabelHorizontalAlignment', 'center', 'HandleVisibility', 'off');
    ylim([min([d(:,5); S(k).V; fh.tecs.Vmin]) - 1, max(d(:,5)) + 0.5]);   % room for the label under the limit line
    ylabel('Airspeed [m/s]'); legend('Airspeed', 'Airspeed command', 'Location', 'northeast');
    nexttile(tl); plot(t, 100*d(:,7), 'LineWidth', 1.6); grid on; ylim([0 105]); ylabel('Throttle [%]');
    nexttile(tl); plot(t, d(:,1), '--', t, d(:,2), 'LineWidth', 1.3); grid on;
    ylabel('Pitch [deg]'); legend('Pitch command (energy controller)', 'Pitch', 'Location', 'northeast');
    xlabel('Time [s]');
    title(tl, {['FireHawk: ' S(k).title], ...
               'Energy controller, nonlinear model. Throttle sets total energy, pitch trades height for speed.'}, ...
          'FontWeight', 'bold');
    firehawk_savefig(fg, sprintf('tecs_scenario_%d', k));
end

%% Local functions
function [A5, B5] = linearize5(f, t)
% Numerical linearization of firehawk_eom at trim; keep V, alpha, q, theta, prop speed.
A = zeros(7);  B = zeros(7,1);
for j = 1:7
    dx = zeros(7,1);  dx(j) = 1e-6*max(1, abs(t.x0(j)));
    A(:,j) = (firehawk_eom(t.x0+dx, t.de, t.thr, f) - firehawk_eom(t.x0-dx, t.de, t.thr, f))/(2*dx(j));
end
dd = 1e-6;
B(:,1) = (firehawk_eom(t.x0, t.de+dd, t.thr, f) - firehawk_eom(t.x0, t.de-dd, t.thr, f))/(2*dd);
k = [1 2 3 4 7];
A5 = A(k,k);  B5 = B(k);
end

function r = margins5(f, A5, B5)
% Same loop as firehawk_block1_analysis, with the 5-state nonlinear linearization.
G  = ss(A5, B5, [0 0 1 0 0; 0 0 0 1 0], [0; 0]) * tf(1, [f.tau_servo 1]);
Gd = c2d(G, f.Ts, 'zoh');
z  = tf('z', f.Ts);
K  = [f.Kq, f.Kp + f.Ki*f.Ts/(z - 1)];
m  = allmargin(K * Gd * z^(-f.delaySamples));
gm = 20*log10(m.GainMargin);  gm = gm(:);
r.PM     = min([m.PhaseMargin(:); NaN]);
r.GMlow  = max([gm(gm < 0); -Inf]);
r.GMhigh = min([gm(gm > 0);  Inf]);
r.stable = m.Stable;
end

function s = passstr(b)
if b, s = 'PASS'; else, s = 'FAIL'; end
end

function s = yn(b)
if b, s = 'yes'; else, s = 'no'; end
end
