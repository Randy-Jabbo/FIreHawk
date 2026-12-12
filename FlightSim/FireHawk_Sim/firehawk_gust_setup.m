function fh = firehawk_gust_setup(fh, W20_kt, T, seed, sens_on)
%FIREHAWK_GUST_SETUP  Load the wind table and sensor noise into fh for FireHawk_Gusts.slx.
%   fh = firehawk_gust_setup(fh, W20_kt, T, seed, sens_on)
%
%   W20_kt   wind at 20 ft [kt]: 0 still, 15 light, 30 moderate, 45 severe
%   T        flight length [s]
%   seed     20261113 matches firehawk_wind_check
%   sens_on  1 = noisy sensors + estimator (default), 0 = perfect sensors
%
%   Sets fh.gust, fh.sens_N, fh.sens_on and commands level flight at cruise for T seconds.
%   Example:  firehawk_params;  fh = firehawk_gust_setup(fh, 30, 60, 20261113, 1);
if nargin < 5, sens_on = 1; end
h_flight = 120;  t_on = 5;                             % same flight as firehawk_wind_check
fh.gust    = firehawk_gust(fh, W20_kt, T, seed, h_flight, t_on);
ns         = ceil(T/fh.Ts);                            % same table as firehawk_noise_check
fh.sens_N  = reshape(firehawk_randn(7*ns, seed + 1), ns, 7);
fh.sens_on = sens_on;
fh.cmd_h = 0;  fh.cmd_V = fh.V;  fh.Tstop_tecs = T;
end
