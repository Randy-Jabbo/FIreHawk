%% firehawk_block1_analysis.m
% SDR Block 1 checks, items 1-4. Needs Control System Toolbox.
% Also runs the Simulink pitch loop if the model exists.

clear fh; firehawk_params;
a = fh.aero;

%% Block 1, item 1 - Open-loop stability check (expect unstable)
fprintf('\n=== Item 1: Open-loop stability ===\n');
fprintf('Neutral point: %.3f m from nose | CG: %.3f m | static margin: %+.1f%% MAC\n', ...
        a.x_np, fh.x_cg, 100*a.SM);
p = eig(fh.A_sp);
fprintf('Open-loop poles: %s\n', mat2str(p.', 3));
if any(real(p) > 1e-9)
    t2 = log(2) / max(real(p));
    fprintf('UNSTABLE as required (SR-10). Time to double: %.2f s\n', t2);
else
    fprintf('WARNING: aircraft is stable. Move the CG aft of the neutral point.\n');
end

%% Block 1, item 2 - Nominal loop margins (loop broken at elevator input)
fprintf('\n=== Item 2: Nominal margins ===\n');
fprintf('%-28s %8s %10s %10s %8s %6s\n', 'Case', 'PM[deg]', 'GMlow[dB]', 'GMhigh[dB]', 'Stable', 'Pass');
print_row('Nominal', margins_for(fh), fh);

f1 = figure('Name', 'FireHawk pitch loop: stability margins', 'Position', [100 100 900 600]);
margin(loop_tf(fh)); grid on;       % MATLAB writes the gain and phase margin in the title
firehawk_savefig(f1, 'pitch_loop_margins');

%% Block 1, item 3 - Variation testing: airspeed x CG position
%  Gains are scaled with airspeed. The last CG case is the aft limit.
fprintf('\n=== Item 3: Variation sweep (airspeed x static margin, gains scaled with airspeed) ===\n');
fprintf('%-28s %8s %10s %10s %8s %6s\n', 'Case', 'PM[deg]', 'GMlow[dB]', 'GMhigh[dB]', 'Stable', 'Pass');
for V = [13 15 18 22 25]
    for SMt = [0.05 -0.02 fh.SM_target fh.SM_aft]   % + stable ... - unstable
        f = fh; f.V = V;
        f.x_cg = a.x_np - SMt*a.cbar;           % place CG for this static margin
        [f.A_sp, f.B_sp] = firehawk_plant(f);
        s = firehawk_gain_scale(V, fh);  f.Kp = s*fh.Kp;  f.Ki = s*fh.Ki;  f.Kq = s*fh.Kq;
        print_row(sprintf('V=%2d m/s, SM=%+4.0f%% MAC', V, 100*SMt), margins_for(f), fh);
    end
end

%% Block 1, item 4 - Hardware characterization (servo lag and latency)
fprintf('\n=== Item 4: Servo lag and latency sweep ===\n');
fprintf('%-28s %8s %10s %10s %8s %6s\n', 'Case', 'PM[deg]', 'GMlow[dB]', 'GMhigh[dB]', 'Stable', 'Pass');
for tau = [0.03 0.05 0.08 0.10]
    for d = [1 2]
        f = fh; f.tau_servo = tau; f.delaySamples = d;
        print_row(sprintf('tau=%.2f s, delay=%d smp', tau, d), margins_for(f), fh);
    end
end

%% Time-domain check in Simulink (if the model has been built)
mdl = 'FireHawk_PitchLoop_v2';                   % v2 has its own servo block and airspeed gain scaling
if ~exist([mdl '.slx'], 'file'), mdl = 'FireHawk_PitchLoop'; end
if exist([mdl '.slx'], 'file')
    out = sim(mdl);
    y = out.get('fh_out');
    f2 = figure('Name', 'FireHawk pitch step + disturbance', 'Position', [140 140 900 520]);
    plot(y.time, y.signals.values, 'LineWidth', 1.6); grid on;
    legend('Pitch command', 'Pitch angle', 'Elevator position', 'Location', 'best');
    xlabel('Time [s]'); ylabel('Angle [deg]');
    title({'FireHawk closed-loop pitch response (linear design model)', ...
           '5° pitch-up command at 1 s, 2° elevator disturbance at 6 s'});
    firehawk_savefig(f2, 'pitch_step_response');
else
    fprintf('\nBuild FireHawk_PitchLoop_v2.slx to get the time-domain plot.\n');
end

%% Local functions
function L = loop_tf(fh)
% Open-loop transfer function at the elevator input (negative feedback).
% Plant outputs used by the controller: q (state 3) and theta (state 4).
G  = ss(fh.A_sp, fh.B_sp, [0 0 1 0; 0 0 0 1], [0; 0]) * tf(1, [fh.tau_servo 1]);
Gd = c2d(G, fh.Ts, 'zoh');
z  = tf('z', fh.Ts);
K  = [fh.Kq, fh.Kp + fh.Ki*fh.Ts/(z - 1)];         % de = -K*[q; theta]
L  = K * Gd * z^(-fh.delaySamples);
end

function r = margins_for(fh)
m  = allmargin(loop_tf(fh));
gm = 20*log10(m.GainMargin);
gm = gm(:);
r.PM     = min([m.PhaseMargin(:); NaN]);   % NaN only if there is no crossover
r.GMlow  = max([gm(gm < 0); -Inf]);        % how far gain can drop (unstable plants have one)
r.GMhigh = min([gm(gm > 0);  Inf]);        % how far gain can rise
r.stable = m.Stable;
end

function print_row(name, r, fh)
pass = r.stable && r.PM >= fh.PM_req && ...
       abs(r.GMlow) >= fh.GM_req && abs(r.GMhigh) >= fh.GM_req;
fprintf('%-28s %8.1f %10.1f %10.1f %8d %6s\n', name, r.PM, r.GMlow, r.GMhigh, r.stable, tern(pass));
end

function s = tern(b)
if b, s = 'PASS'; else, s = 'FAIL'; end
end
