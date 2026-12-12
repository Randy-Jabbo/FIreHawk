%% firehawk_sim_gust_check.m
% Runs FireHawk_Gusts.slx in moderate turbulence with perfect and noisy sensors, at two CGs.
% Same gusts and noise as firehawk_wind_check and firehawk_noise_check, so the numbers
% should be close to those scripts but not identical (the Simulink servo has no deadband
% or slop). Under a minute.

clear fh CG; firehawk_params;
mdl = 'FireHawk_Gusts';
if ~exist([mdl '.slx'], 'file')
    fprintf('\n%s.slx not found: build it first, then run this again.\n', mdl);
    return
end
T = 60;  t_meas = 10;  seed = 20261113;  W20 = 30;
CG = struct('name', {sprintf('Target CG (%.0f%% MAC unstable)', -100*fh.SM_target), ...
                     sprintf('Aft CG limit (%.0f%% MAC unstable)', -100*fh.SM_aft)}, ...
            'SM', {fh.SM_target, fh.SM_aft});
sname = {'Perfect sensors', 'Fused (gyro + accel)'};
a_st = rad2deg(fh.alpha0L + fh.CLmax/fh.aero.CLa);
V_st = sqrt(2*fh.mass*9.81/(fh.rho*fh.aero.S*fh.CLmax));
fprintf('\n=== Simulink (%s): moderate turbulence (%d kt wind), %d s at 120 m ===\n', mdl, W20, T);
fprintf('%-30s %-21s | %7s %7s | %7s %7s | %6s %6s | %6s | %7s | %s\n', 'CG', 'Sensors', ...
        'est err', 'est err', 'height', 'height', 'speed', 'speed', 'AoA', 'elev', '');
fprintf('%-30s %-21s | %7s %7s | %7s %7s | %6s %6s | %6s | %7s | %s\n', '', '', ...
        'RMS deg', 'max deg', 'RMS m', 'max m', 'min', 'max', 'max', 'RMS deg', '');
for c = 1:numel(CG)
    f = fh;
    f.x_cg = fh.aero.x_np - CG(c).SM*fh.aero.cbar;
    [f.A_sp, f.B_sp, f.aero] = firehawk_plant(f);
    f.trim = firehawk_trim(f, f.V);
    for s = 0:1
        f2  = firehawk_gust_setup(f, W20, T, seed, s);
        in  = Simulink.SimulationInput(mdl);
        in  = in.setVariable('fh', f2);                 % overrides fh for this run only
        out = sim(in);
        for nm = {'tecs_out', 'gust_xm'}
            if ~any(strcmp(out.who, nm{1}))
                error('%s did not log %s. It logged: %s', mdl, nm{1}, strjoin(out.who, ', '));
            end
        end
        y  = out.get('tecs_out');  t = y.time;  d = y.signals.values;   % th_cmd th de alpha [deg], V, h, thr
        e  = out.get('gust_xm');   te = e.time;  xm = e.signals.values;
        if ndims(xm) == 3, xm = squeeze(xm).'; end      % -> N x 7
        err = rad2deg(xm(:,4)) - interp1(t, d(:,2), te);
        m  = t >= t_meas;  me = te >= t_meas;
        h_rms = sqrt(mean(d(m,6).^2));  h_max = max(abs(d(m,6)));
        a_max = max(d(m,4));  V_min = min(d(m,5));  V_max = max(d(m,5));
        de_rms = sqrt(mean((d(m,3) - rad2deg(f.trim.de)).^2));
        ok = a_max <= a_st - 2 && V_min >= 1.2*V_st && h_max <= 15;
        if ok, verdict = 'OK'; else, verdict = 'CHECK'; end
        fprintf('%-30s %-21s | %7.2f %7.2f | %7.2f %7.2f | %6.2f %6.2f | %6.1f | %7.2f | %s\n', CG(c).name, sname{s+1}, ...
                sqrt(mean(err(me).^2)), max(abs(err(me))), h_rms, h_max, V_min, V_max, a_max, de_rms, verdict);
    end
end
fprintf('(Compare with firehawk_wind_check and firehawk_noise_check: close, not identical.)\n');
fh = firehawk_gust_setup(fh, W20, T, seed, 1);          % leave fh ready for a manual run of the model
