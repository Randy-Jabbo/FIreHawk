function e = firehawk_estimator_init(fh)
%FIREHAWK_ESTIMATOR_INIT  Estimator memory at the start of a flight (level, cruise speed).
%   e = firehawk_estimator_init(fh)
e = struct('theta', fh.trim.theta, 'bias', 0, 'V', fh.V, 'h', 0, 'hd', 0, ...
           'n', 0, 'gN', fh.V, 'gU', 0, 'vN', fh.V, 'vU', 0, 'fN', 0, 'fU', 9.81);
end
