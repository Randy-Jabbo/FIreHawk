function m = firehawk_sensors(x, xdot, wind, fh, n)
%FIREHAWK_SENSORS  Simulated Pixhawk sensor readings for one sample.
%   m = firehawk_sensors(x, xdot, wind, fh, n)
%
%   x, xdot  true state and its derivative (firehawk_eom_wind)
%   wind     wind vector given to firehawk_eom_wind
%   n        7 unit random numbers: gyro, accel x, accel up, airspeed, baro, GPS fwd, GPS up
%
%   m.gyro      pitch rate [rad/s] = true + bias + noise
%   m.fx, m.fu  accelerometer along the nose and up through the roof [m/s^2]
%   m.V, m.h    airspeed [m/s] and baro height [m]
%   m.vN, m.vU  GPS ground velocity, forward and up [m/s]
%
%   The accelerometer reads gravity plus every other force, so atan2(fx, fu) is only
%   the pitch angle when the plane is not accelerating.
g0 = 9.81;  s = fh.sens;
V = x(1);  th = x(4);  gam = x(4) - x(2);  gamd = xdot(4) - xdot(2);
aN = xdot(1)*cos(gam) - V*sin(gam)*gamd + wind(3);     % acceleration over the ground, forward
aU = xdot(1)*sin(gam) + V*cos(gam)*gamd + wind(4);     % and up
fN = aN;  fU = aU + g0;                                % what an accelerometer feels (acceleration minus gravity)
m.fx   =  fN*cos(th) + fU*sin(th) + s.accel_noise*n(2);
m.fu   = -fN*sin(th) + fU*cos(th) + s.accel_noise*n(3);
m.gyro = x(3) + s.gyro_bias + s.gyro_noise*n(1);
m.V    = x(1) + s.V_noise*n(4);
m.h    = x(5) + s.h_noise*n(5);
m.vN   = V*cos(gam) + wind(1) + s.gps_noise*n(6);
m.vU   = V*sin(gam) + wind(2) + s.gps_noise*n(7);
end
