function w = firehawk_randn(n, seed)
%FIREHAWK_RANDN  Repeatable normal random numbers (Park-Miller + Box-Muller).
%   w = firehawk_randn(n, seed)
%   Same numbers in any MATLAB version, so gust and noise results do not change.
%   Seeds under 100000 are offset because a small seed gives a bad first sample.
if seed < 100000, seed = seed + 20260000; end
m = 2147483647;  s = seed;  u = zeros(2*n, 1);
for i = 1:2*n
    s = mod(16807*s, m);  u(i) = s/m;
end
w = sqrt(-2*log(u(1:n))).*cos(2*pi*u(n+1:2*n));
end
