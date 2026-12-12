%% firehawk_sitl3d.m
% FireHawk physics for ArduPilot SITL with roll and yaw, so ArduPlane can turn,
% fly a circuit and loiter. Pitch and roll/yaw are joined as in firehawk_turn_check.
%
%   ArduPlane (WSL)  --UDP 9002: servo PWM-->  MATLAB (this script)
%                    <--JSON: IMU, attitude, position, velocity, airspeed--
%
% Limits: turns are taken as coordinated, the roll/yaw model is linear on estimated
% geometry, and there is no ground. The plane is held 100 m above home pointing
% north until LAUNCH (0 to 18 m/s in 2 s).
%
% Servo mapping, 1000..2000 us:
%   SERVO1 aileron  -> -25..+25 deg (+ roll right)      SERVO3 throttle -> 0..1
%   SERVO2 elevator -> -25..+25 deg (+ nose up)         SERVO4 rudder   -> -25..+25 deg (+ nose right)
% If it rolls or yaws the wrong way at release, set SERVO1_REVERSED or SERVO4_REVERSED
% in firehawk_sitl3d.parm.
%
% Arm in CRUISE, then press LAUNCH. STOP saves firehawk_sitl3d_log.mat and plots it.

clear fh; firehawk_params;
H0      = 100;                 % [m] start height above home
A_LAUNCH = 9;                  % [m/s^2] launch acceleration (0 -> 18 m/s in 2 s)
dt_max  = 0.01;                % [s] largest step we take per SITL frame
sub_dt  = 0.001;               % [s] RK4 sub-step (same as the Simulink models)

%% Wind and gusts. Set all three to 0 for still air.
WIND_KT   = 10;                % [kt] steady wind speed
WIND_FROM = 270;               % [deg] direction the wind blows from (270 = west, across the first leg)
GUST_KT   = 15;                % [kt] turbulence level: 15 light, 30 moderate, 45 severe
GUST_SEED = 20261118;               % any whole number: same number = same gusts
GUST_T    = 1800;              % [s] length of the gust table (after that the last value is held)
GUST_ON   = 30;                % [s] after release that the gusts start (lets the launch settle first)

%% UDP port 9002 (MATLAB built-in udpport; allow it through Windows Firewall)
clear u                         % release port 9002 if a previous run left it open
u = udpport("datagram", "IPV4", "LocalPort", 9002);
fprintf('Listening on UDP 9002. Start ArduPlane SITL in WSL now.\n');

%% LAUNCH and STOP buttons
ui = figure('Name', 'FireHawk SITL', 'MenuBar', 'none', 'NumberTitle', 'off', ...
            'Position', [100 100 300 150]);
uicontrol(ui, 'Style', 'pushbutton', 'String', 'LAUNCH', 'FontSize', 14, ...
          'Position', [20 80 260 50], 'Callback', @(~,~) setappdata(ui, 'launch', true));
uicontrol(ui, 'Style', 'pushbutton', 'String', 'STOP', 'FontSize', 14, ...
          'Position', [20 20 260 50], 'Callback', @(~,~) setappdata(ui, 'stop', true));
setappdata(ui, 'launch', false);  setappdata(ui, 'stop', false);

%% Initial state: trimmed cruise
LT = firehawk_sitl_lat_table(fh);                % roll/yaw model at a range of airspeeds
W = [];
if WIND_KT > 0 || GUST_KT > 0
    W.wN = -WIND_KT*0.5144*cosd(WIND_FROM);  W.wE = -WIND_KT*0.5144*sind(WIND_FROM);   % the way the air moves
    W.G  = firehawk_gust(fh, GUST_KT, GUST_T, GUST_SEED, H0, GUST_ON);
    G2   = firehawk_gust(fh, GUST_KT, GUST_T, GUST_SEED + 1000, H0, GUST_ON);
    W.vg = G2.Wx;                                % side gust: a second, independent gust history
    fprintf('Wind %g kt from %g deg. Gusts: level %g kt (RMS %.2f m/s forward, %.2f m/s vertical), starting %g s after release.\n', ...
            WIND_KT, WIND_FROM, GUST_KT, W.G.sig_u*(GUST_KT > 0), W.G.sig_w*(GUST_KT > 0), GUST_ON);
end
S  = firehawk_sitl_step([], [], 0, fh, LT);      % trimmed cruise, wings level, heading north
t = 0;   phase = "hold";   Vl = 0;   xl = 0;   last_frame = -1;
LOG_DT = 0.02;                           % log at 50 Hz (ArduPlane runs ~1000 frames/s)
N = 200000;  LOG = nan(N, 17);  k = 0;   % t, flying, V, alpha, theta, h, north, east, bank, heading, de, da, dr, thr, gust fwd, gust up, gust side
next_print = 0;  next_log = 0;  nframes = 0;

while ishandle(ui) && ~getappdata(ui, 'stop')
    % wait for a servo packet from ArduPlane
    if u.NumDatagramsAvailable == 0
        pause(0.0005);
        continue
    end
    pkt = read(u, u.NumDatagramsAvailable, "uint8");
    pkt = pkt(end);                                  % newest packet only
    b = uint8(pkt.Data);
    if numel(b) < 40, continue, end
    magic = typecast(b(1:2), 'uint16');
    rate  = double(typecast(b(3:4), 'uint16'));
    frame = double(typecast(b(5:8), 'uint32'));
    pwm   = double(typecast(b(9:40), 'uint16'));
    if magic ~= 18458, continue, end
    if frame < last_frame                            % ArduPlane restarted
        S = firehawk_sitl_step([], [], 0, fh, LT);  t = 0;  phase = "hold";  Vl = 0;  xl = 0;
        setappdata(ui, 'launch', false);
        fprintf('SITL restarted: FireHawk reset (held, waiting for LAUNCH).\n');
    elseif frame == last_frame
        continue                                     % duplicate
    end
    last_frame = frame;

    dt  = min(1/max(rate, 1), dt_max);

    if phase == "hold" && getappdata(ui, 'launch')
        phase = "launch";
        fprintf('t = %.1f s: LAUNCH\n', t);
    end

    % move the plane forward one frame
    th = fh.trim.theta;  hgt = 0;  V0 = fh.trim.x0(1);
    J = struct();
    switch phase
        case "hold"                                  % held still in the air
            J.imu.gyro = [0 0 0];  J.imu.accel_body = [9.81*sin(th), 0, -9.81*cos(th)];
            J.position = [0 0 -H0];  J.attitude = [0 th 0];  J.velocity = [0 0 0];  J.airspeed = 0;
        case "launch"                                % thrown: speed up to 18 m/s, straight north
            a  = A_LAUNCH*(Vl < V0);
            Vl = min(V0, Vl + A_LAUNCH*dt);  xl = xl + Vl*dt;
            J.imu.gyro = [0 0 0];  J.imu.accel_body = [a*cos(th) + 9.81*sin(th), 0, a*sin(th) - 9.81*cos(th)];
            J.position = [xl 0 -H0];  J.attitude = [0 th 0];  J.velocity = [Vl 0 0];  J.airspeed = Vl;
            if Vl >= V0
                phase = "fly";  S.N = xl;
                fprintf('t = %.1f s: released at %.0f m/s. ArduPlane is flying FireHawk.\n', t, Vl);
            end
        case "fly"                                   % FireHawk dynamics: pitch + roll/yaw
            [S, J] = firehawk_sitl_step(S, pwm, dt, fh, LT, W);
            J.position(3) = J.position(3) - H0;
            hgt = S.x(5);
    end
    t = t + dt;

    % reply to ArduPlane
    J.timestamp = t;
    write(u, uint8(sprintf('\n%s\n', jsonencode(J))), "uint8", pkt.SenderAddress, pkt.SenderPort);

    % log and progress
    if phase ~= "hold" && t >= next_log && k < N   % log from LAUNCH on, 50 Hz
        k = k + 1;
        fl = phase == "fly";
        LOG(k,:) = [t, fl, J.airspeed, rad2deg(S.x(2))*fl, rad2deg(J.attitude(2)), hgt, J.position(1), J.position(2), ...
                    rad2deg(J.attitude(1)), rad2deg(J.attitude(3)), rad2deg(S.srv(1))*fl, rad2deg(S.srv(2))*fl, rad2deg(S.srv(3))*fl, S.thr, S.gust*fl];
        next_log = t + LOG_DT;
        if k == N, fprintf('Log full (%d s of flight). Still flying, no longer logging.\n', round(N*LOG_DT)); end
    end
    nframes = nframes + 1;
    if mod(nframes, 50) == 0, drawnow limitrate; end    % lets the buttons respond
    if t >= next_print
        fprintf('t=%6.1f s  [%-6s]  V=%5.1f m/s  h=%6.1f m  pitch=%5.1f  bank=%6.1f  heading=%4.0f deg  elev=%5.1f  ail=%5.1f deg  thr=%3.0f%%\n', ...
                t, phase, J.airspeed, hgt, rad2deg(J.attitude(2)), rad2deg(J.attitude(1)), mod(rad2deg(J.attitude(3)), 360), ...
                rad2deg(S.srv(1)), rad2deg(S.srv(2)), 100*S.thr);
        next_print = next_print + 5;
    end
end

%% Save and plot
clear u                         % release port 9002 for the next run
LOG = LOG(1:k,:);
WIND = struct('wind_kt', WIND_KT, 'wind_from_deg', WIND_FROM, 'gust_kt', GUST_KT, 'gust_seed', GUST_SEED, 'gust_on_s', GUST_ON);
stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
save('firehawk_sitl3d_log.mat', 'LOG', 'WIND');
save(['firehawk_sitl3d_log_' stamp '.mat'], 'LOG', 'WIND');      % a dated copy, so the next run does not overwrite this one
if ishandle(ui), close(ui); end
if any(LOG(:,2) == 1)
    L = LOG(LOG(:,2) == 1, :);                       % the flying part only
    L(:,1) = L(:,1) - L(1,1);                        % time from release
    fg = figure('Name', 'FireHawk flown by ArduPlane (3D)', 'Position', [80 60 1200 800]);
    tl = tiledlayout(fg, 4, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    ax = nexttile(tl, 1, [4 1]);  plot(ax, L(:,8), L(:,7), 'LineWidth', 1.5);  grid(ax, 'on');  axis(ax, 'equal');
    hold(ax, 'on');  plot(ax, L(1,8), L(1,7), 'o', 'MarkerSize', 8, 'LineWidth', 1.5);
    xlabel(ax, 'East [m]');  ylabel(ax, 'North [m]');  title(ax, 'Ground track (circle = release point)');
    ax = nexttile(tl, 2);  plot(ax, L(:,1), L(:,6), 'LineWidth', 1.5);  grid(ax, 'on');  ylabel(ax, 'Height above start [m]');
    ax = nexttile(tl, 4);  plot(ax, L(:,1), L(:,3), 'LineWidth', 1.5);  grid(ax, 'on');  ylabel(ax, 'Airspeed [m/s]');
    yline(ax, fh.tecs.Vmin, ':', 'Minimum allowed airspeed');
    ax = nexttile(tl, 6);  plot(ax, L(:,1), L(:,9), L(:,1), L(:,5), 'LineWidth', 1.2);  grid(ax, 'on');
    ylabel(ax, 'Angle [deg]');  legend(ax, 'Bank', 'Pitch', 'Location', 'best');
    ax = nexttile(tl, 8);  plot(ax, L(:,1), L(:,11), L(:,1), L(:,12), L(:,1), 100*L(:,14)/10, 'LineWidth', 1.1);  grid(ax, 'on');
    ylabel(ax, 'Deflection [deg]');  xlabel(ax, 'Time since release [s]');  legend(ax, 'Elevator', 'Aileron', 'Throttle / 10 [%]', 'Location', 'best');
    title(tl, {'FireHawk flown by the ArduPlane autopilot, with turns (software-in-the-loop)', ...
               'ArduPlane flight code runs unmodified. The aircraft physics is our MATLAB model.', ...
               sprintf('Wind %g kt from %g deg, gust level %g kt (15 = light, 30 = moderate).', WIND_KT, WIND_FROM, GUST_KT)}, ...
          'FontWeight', 'bold');
    firehawk_savefig(fg, ['sitl3d_flight_' stamp]);
end
fprintf('Saved %d frames to firehawk_sitl3d_log.mat\n', k);
