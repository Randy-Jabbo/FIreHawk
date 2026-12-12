function [xdot, aux] = firehawk_eom(x, de, thr, fh)
%FIREHAWK_EOM  Nonlinear pitch-plane equations of motion, still air.
%   [xdot, aux] = firehawk_eom(x, de, thr, fh)
%   Wrapper around firehawk_eom_wind with zero wind. States and outputs are listed there.

[xdot, aux] = firehawk_eom_wind(x, de, thr, fh, zeros(5,1));
end
