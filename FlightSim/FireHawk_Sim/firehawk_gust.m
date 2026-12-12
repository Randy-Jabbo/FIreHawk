function G = firehawk_gust(fh, W20_kt, T, seed, h_m, t_on)
%FIREHAWK_GUST  Dryden turbulence time history (MIL-F-8785C, low altitude).
%   G = firehawk_gust(fh, W20_kt, T, seed, h_m, t_on)
%
%   W20_kt  wind at 20 ft [kt]: 15 light, 30 moderate, 45 severe
%   T       length [s]
%   seed    same seed = same gusts
%   h_m     height above ground [m] (model is valid below 300 m)
%   t_on    turbulence start time [s], fades in over 2 s
%
%   G.t, G.Wx (+ tailwind), G.Wh (+ updraft) [m/s], sampled every fh.Ts
%   G.Wxd, G.Whd      rates [m/s^2], constant between samples
%   G.qg              pitch-rate gust [rad/s]
%   G.sig_u, G.sig_w  RMS gust speeds [m/s];  G.Lu, G.Lw  scale lengths [m]
%
%   Lw = h,  Lu = h/(0.177 + 0.000823 h)^1.2          (h in ft)
%   sig_w = 0.1*W20,  sig_u = sig_w/(0.177 + 0.000823 h)^0.4
%   Filters are discretized exactly, so gust strength does not depend on fh.Ts.
%   Steady wind is not included.

dt = fh.Ts;  n = round(T/dt) + 1;  V = fh.V;
t  = (0:n-1)'*dt;
hf = min(max(h_m/0.3048, 10), 1000);                 % height in feet, inside the model's range
W20 = W20_kt*0.514444;                               % knots -> m/s
k   = 0.177 + 0.000823*hf;
Lw  = hf*0.3048;            Lu = hf/k^1.2*0.3048;    % gust lengths [m]
sw  = 0.1*W20;              su = sw/k^0.4;           % RMS gust speeds [m/s]
xi  = firehawk_randn(3*n, seed);                     % three independent streams
x1 = xi(1:n);  x2 = xi(n+1:2*n);  x3 = xi(2*n+1:3*n);

%% Forward gust: first-order (exact)
a  = exp(-V*dt/Lu);
Wx = zeros(n,1);  Wx(1) = su*x1(1);
for i = 1:n-1
    Wx(i+1) = a*Wx(i) + su*sqrt(1 - a^2)*x1(i+1);
end

%% Vertical gust: second-order (exact discretization, Van Loan's method)
tau = Lw/V;  K = sw*sqrt(Lw/(pi*V));
A = [0 1; -1/tau^2 -2/tau];  B = [0; 1];  C = (K/tau^2)*[1, sqrt(3)*tau];
Qc = pi*(B*B');                                      % white noise strength that goes with these filters
M  = expm([-A, Qc; zeros(2), A']*dt);
Ad = M(3:4,3:4)';   Qd = Ad*M(1:2,3:4);   Qd = (Qd + Qd')/2;
P  = reshape(-(kron(eye(2), A) + kron(A, eye(2))) \ Qc(:), 2, 2);   % steady-state spread of the filter states
Lq = chol(Qd, 'lower');  Lp = chol((P + P')/2, 'lower');
z  = Lp*[x2(1); x3(1)];
Wh = zeros(n,1);  Wh(1) = C*z;
for i = 1:n-1
    z = Ad*z + Lq*[x2(i+1); x3(i+1)];
    Wh(i+1) = C*z;
end

%% Fade in from still air
fade = min(max((t - t_on)/2, 0), 1);
Wx = Wx.*fade;  Wh = Wh.*fade;

%% Rates of change (constant between table points) and the pitch-rate gust
Wxd = [diff(Wx)/dt; 0];   Whd = [diff(Wh)/dt; 0];
c = exp(-dt/(4*fh.b_w/(pi*V)));
qg = zeros(n,1);
for i = 1:n-1
    qg(i+1) = c*qg(i) + (1 - c)*(-Whd(i)/V);
end

G = struct('t', t, 'Wx', Wx, 'Wh', Wh, 'Wxd', Wxd, 'Whd', Whd, 'qg', qg, ...
           'sig_u', su, 'sig_w', sw, 'Lu', Lu, 'Lw', Lw, 'dt', dt);
end
