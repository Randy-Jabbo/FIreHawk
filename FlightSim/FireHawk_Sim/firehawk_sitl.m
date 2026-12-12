%% firehawk_sitl.m
% FireHawk physics for ArduPilot SITL (JSON interface), pitch plane only.
%
%   ArduPlane (WSL)  --UDP 9002: servo PWM-->  MATLAB (this script)
%                    <--JSON: IMU, attitude, position, velocity, airspeed--
%
% Runs in lockstep, so MATLAB can be slower than real time.
% Roll and yaw are held at zero: fly missions straight north.
% No ground. The plane is held 100 m above home until LAUNCH, then accelerates
% to 18 m/s in 2 s and the model takes over.
%
% SERVO2 elevator: 1000..2000 us -> -25..+25 deg (+ nose up)
% SERVO3 throttle: 1000..2000 us -> 0..1
%
% Arm in CRUISE, then press LAUNCH. STOP saves firehawk_sitl_log.mat and plots it.

clear fh; firehawk_params;
H0      = 100;                 % [m] start height above home
A_LAUNCH = 9;                  % [m/s^2] launch acceleration (0 -> 18 m/s in 2 s)
dt_max  = 0.01;                % [s] largest step we take per SITL frame
sub_dt  = 0.001;               % [s] RK4 sub-step (same as the Simulink models)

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
x = fh.trim.x0;   t = 0;   phase = "hold";   Vl = 0;   xl = 0;   last_frame = -1;
LOG_DT = 0.02;                           % log at 50 Hz (ArduPlane runs ~1000 frames/s)
N = 200000;  LOG = nan(N, 9);  k = 0;    % t, flying, V, alpha, theta, h, xpos, de, thr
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
        x = fh.trim.x0;  t = 0;  phase = "hold";  Vl = 0;  xl = 0;
        setappdata(ui, 'launch', false);
        fprintf('SITL restarted: FireHawk reset (held, waiting for LAUNCH).\n');
    elseif frame == last_frame
        continue                                     % duplicate
    end
    last_frame = frame;

    % servo outputs -> model inputs
    de  = fh.de_max * min(max((pwm(2) - 1500)/500, -1), 1);
    thr = min(max((pwm(3) - 1000)/1000, 0), 1);
    dt  = min(1/max(rate, 1), dt_max);

    if phase == "hold" && getappdata(ui, 'launch')
        phase = "launch";
        fprintf('t = %.1f s: LAUNCH\n', t);
    end

    % move the plane forward one frame
    th = fh.trim.theta;  q = 0;  hgt = 0;
    switch phase
        case "hold"                                  % held still in the air
            V = 0;  xn = 0;
            fx = 9.81*sin(th);  fz = -9.81*cos(th);
            vel = [0 0 0];
        case "launch"                                % thrown: speed up to 18 m/s
            a  = A_LAUNCH*(Vl < x(1));
            Vl = min(x(1), Vl + A_LAUNCH*dt);  xl = xl + Vl*dt;
            V = Vl;  xn = xl;
            fx = a*cos(th) + 9.81*sin(th);  fz = a*sin(th) - 9.81*cos(th);
            vel = [V 0 0];
            if Vl >= x(1)
                phase = "fly";  x(6) = xl;
                fprintf('t = %.1f s: released at %.0f m/s. ArduPlane is flying FireHawk.\n', t, Vl);
            end
        case "fly"                                   % FireHawk dynamics
            nsub = max(1, ceil(dt/sub_dt));  h = dt/nsub;
            for i = 1:nsub
                k1 = firehawk_eom(x, de, thr, fh);
                k2 = firehawk_eom(x + h/2*k1, de, thr, fh);
                k3 = firehawk_eom(x + h/2*k2, de, thr, fh);
                k4 = firehawk_eom(x + h*k3,   de, thr, fh);
                x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
            end
            xd = firehawk_eom(x, de, thr, fh);
            V = x(1);  al = x(2);  q = x(3);  th = x(4);  hgt = x(5);  xn = x(6);
            gam  = th - al;   gamd = xd(4) - xd(2);      % flight-path angle and its rate
            aN = xd(1)*cos(gam) - V*sin(gam)*gamd;       % acceleration, north/down
            aD = -xd(1)*sin(gam) - V*cos(gam)*gamd;
            fN = aN;  fD = aD - 9.81;                    % accelerometer measures accel - gravity
            fx = cos(th)*fN - sin(th)*fD;                % rotate into body axes
            fz = sin(th)*fN + cos(th)*fD;
            vel = [V*cos(gam), 0, -V*sin(gam)];
    end
    t = t + dt;

    % what the sensors measure
    J.timestamp = t;
    J.imu.gyro       = [0, q, 0];
    J.imu.accel_body = [fx, 0, fz];
    J.position       = [xn, 0, -(hgt + H0)];
    J.attitude       = [0, th, 0];
    J.velocity       = vel;
    J.airspeed       = V;
    write(u, uint8(sprintf('\n%s\n', jsonencode(J))), "uint8", pkt.SenderAddress, pkt.SenderPort);

    % log and progress
    if phase ~= "hold" && t >= next_log && k < N   % log from LAUNCH on, 50 Hz
        k = k + 1;
        LOG(k,:) = [t, phase == "fly", V, rad2deg(x(2))*(phase == "fly"), rad2deg(th), hgt, xn, rad2deg(de), thr];
        next_log = t + LOG_DT;
        if k == N, fprintf('Log full (%d s of flight). Still flying, no longer logging.\n', round(N*LOG_DT)); end
    end
    nframes = nframes + 1;
    if mod(nframes, 50) == 0, drawnow limitrate; end    % lets the buttons respond
    if t >= next_print
        fprintf('t=%6.1f s  [%-6s]  V=%5.1f m/s  h=%6.1f m  pitch=%5.1f deg  elev=%5.1f deg  thr=%3.0f%%\n', ...
                t, phase, V, hgt, rad2deg(th), rad2deg(de), 100*thr);
        next_print = next_print + 5;
    end
end

%% Save and plot
clear u                         % release port 9002 for the next run
LOG = LOG(1:k,:);
save('firehawk_sitl_log.mat', 'LOG');
if ishandle(ui), close(ui); end
if any(LOG(:,2) == 1)
    fg = figure('Name', 'FireHawk flown by ArduPlane', 'Position', [100 100 900 760]);
    tl = tiledlayout(fg, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    LOG = LOG(LOG(:,2) == 1, :);                     % plot the flying part only
    LOG(:,1) = LOG(:,1) - LOG(1,1);                  % time from release
    nexttile(tl); plot(LOG(:,1), LOG(:,6), 'LineWidth', 1.5); grid on; ylabel('Height above start [m]');
    nexttile(tl); plot(LOG(:,1), LOG(:,3), 'LineWidth', 1.5); grid on; ylabel('Airspeed [m/s]');
    yline(fh.tecs.Vmin, ':', 'Minimum allowed airspeed');
    nexttile(tl); plot(LOG(:,1), LOG(:,5), LOG(:,1), LOG(:,8), 'LineWidth', 1.2); grid on;
    ylabel('Angle [deg]'); legend('Pitch', 'Elevator');
    nexttile(tl); plot(LOG(:,1), 100*LOG(:,9), 'LineWidth', 1.5); grid on; ylim([0 105]);
    ylabel('Throttle [%]'); xlabel('Time since release [s]');
    title(tl, {'FireHawk model flown by the ArduPlane autopilot (software-in-the-loop)', ...
               'ArduPlane flight code runs unmodified. The aircraft physics is our MATLAB model (pitch plane).'}, ...
          'FontWeight', 'bold');
    firehawk_savefig(fg, ['sitl_flight_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'))]);
end
fprintf('Saved %d frames to firehawk_sitl_log.mat\n', k);
