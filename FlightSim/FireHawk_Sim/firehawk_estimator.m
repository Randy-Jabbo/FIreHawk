function [e, xm] = firehawk_estimator(e, m, fh, mode)
%FIREHAWK_ESTIMATOR  Sensor readings -> states for the autopilot. Call every fh.Ts.
%   [e, xm] = firehawk_estimator(e, m, fh, mode)
%
%   e     estimator memory from firehawk_estimator_init(fh) (or pass [] on the first call)
%   m     sensor readings from firehawk_sensors
%   mode  pitch source:
%         'fused'      complementary filter, gyro + accelerometer, with the GPS acceleration
%                      taken out of the accelerometer first. Also learns the gyro bias.
%         'fused_raw'  same filter without the GPS correction
%         'gyro'       integrate the gyro only (drifts with the bias)
%         'accel'      atan2(fx, fu) only (no drift, but sees every acceleration)
%   xm    [airspeed; alpha; pitch rate; pitch; height; 0; 0], same order as firehawk_eom.
%         alpha is not measured: it is set so V*sin(pitch - alpha) = estimated climb rate.
%
%   Airspeed gets a first-order filter. Height and climb rate come from the baro
%   through a second-order filter.
if isempty(e)                                          % first call: just hand back the starting memory
    e  = firehawk_estimator_init(fh);
    xm = [e.V; e.theta; 0; e.theta; 0; 0; 0];
else
    [e, xm] = estimator_step(e, m, fh, mode);
end
end

function [e, xm] = estimator_step(e, m, fh, mode)
g0 = 9.81;
Ts = fh.Ts;  k = fh.est;
if mod(e.n, fh.sens.gps_every) == 0                    % a new GPS reading (held in between)
    e.gN = m.vN;  e.gU = m.vU;
end
e.n = e.n + 1;
aN = (e.gN - e.vN)/k.tau_a;  e.vN = e.vN + aN*Ts;      % acceleration over the ground, forward and up:
aU = (e.gU - e.vU)/k.tau_a;  e.vU = e.vU + aU*Ts;      %   the smoothed rate of change of GPS velocity
if strcmp(mode, 'gyro')
    e.theta = e.theta + m.gyro*Ts;
    q = m.gyro;
elseif strcmp(mode, 'accel')
    e.theta = atan2(m.fx, m.fu);
    q = m.gyro;
else                                                   % 'fused' and 'fused_raw'
    c = cos(e.theta);  s = sin(e.theta);
    fN = m.fx*c - m.fu*s;                              % accelerometer turned into forward / up
    fU = m.fx*s + m.fu*c;                              %   using the current pitch estimate
    e.fN = e.fN + (fN - e.fN)*Ts/k.tau_a;              % smoothed the same way as the GPS acceleration
    e.fU = e.fU + (fU - e.fU)*Ts/k.tau_a;
    if strcmp(mode, 'fused')
        FN = aN;  FU = g0 + aU;                        % what it should read if the pitch estimate is right
    else
        FN = 0;   FU = g0;                             % no GPS: assume the plane is not accelerating
    end
    err     = (e.fN*FU - e.fU*FN)/g0^2;                % angle between the two [rad], + = estimate too low
    e.bias  = e.bias - k.ki*err*Ts;                    % a steady disagreement means the gyro has a bias
    q       = m.gyro - e.bias;
    e.theta = e.theta + (q + k.kp*err)*Ts;
end
e.V  = e.V + (m.V - e.V)*Ts/k.tau_V;
eh   = m.h - e.h;
e.h  = e.h + (e.hd + 2*0.7*k.wn_h*eh)*Ts;
e.hd = e.hd + k.wn_h^2*eh*Ts;
al = e.theta - asin(min(max(e.hd/max(e.V, 1), -1), 1));
xm = [e.V; al; q; e.theta; e.h; 0; 0];
end
