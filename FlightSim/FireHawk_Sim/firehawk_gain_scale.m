function s = firehawk_gain_scale(V, fh)
%FIREHAWK_GAIN_SCALE  Airspeed scaling for the pitch gains.
%   s = firehawk_gain_scale(V, fh)
%   s = (fh.V_scale/V)^fh.gs_pow, limited to fh.gs_min..fh.gs_max. s = 1 at fh.V_scale.
%   Elevator power grows with V^2, so the gains back off with speed
%   (same idea as ArduPlane's SCALING_SPEED).
s = (fh.V_scale/max(V, 1))^fh.gs_pow;
s = min(max(s, fh.gs_min), fh.gs_max);
end
