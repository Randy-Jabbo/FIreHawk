function r = firehawk_pitch_margins(fh, V, phi)
%FIREHAWK_PITCH_MARGINS  Pitch-loop margins at any speed and bank. No toolbox needed.
%   r = firehawk_pitch_margins(fh, V, phi)
%
%   Trims the nonlinear model at V and bank phi (default 0) with the CG, flaps and
%   airbrakes set in fh, linearizes, and computes the margins of the digital loop:
%       de = s*[ Kp*(theta_ref - theta) + Ki*integral - Kq*q ]
%
%   r.PM [deg], r.wc [rad/s], r.GM_up, r.GM_dn [dB], r.maxpole (< 1 = stable), r.trim, r.ok
%   GM_dn matters here: an unstable airframe needs a minimum gain.
if nargin < 3, phi = 0; end
tr = firehawk_turn_trim(fh, V, phi);
r.trim = tr;  r.ok = tr.ok;
idx = [1 2 3 4 7];                                     % states kept: V, alpha, q, theta, prop speed
x0 = tr.x0;  A = zeros(5);  B = zeros(5,1);
sc = [1e-4 1e-6 1e-6 1e-6 1e-3];
for j = 1:5
    dx = zeros(7,1);  dx(idx(j)) = sc(j);
    fp = firehawk_eom_wind(x0 + dx, tr.de, tr.thr, fh, zeros(5,1), [phi; 0]);
    fm = firehawk_eom_wind(x0 - dx, tr.de, tr.thr, fh, zeros(5,1), [phi; 0]);
    A(:,j) = (fp(idx) - fm(idx))/(2*sc(j));
end
fp = firehawk_eom_wind(x0, tr.de + 1e-6, tr.thr, fh, zeros(5,1), [phi; 0]);
fm = firehawk_eom_wind(x0, tr.de - 1e-6, tr.thr, fh, zeros(5,1), [phi; 0]);
B(:) = (fp(idx) - fm(idx))/2e-6;
r.A = A;  r.B = B;

Ts = fh.Ts;  d = max(1, round(fh.delaySamples));  tau = fh.tau_servo;  s = firehawk_gain_scale(V, fh);
Ac = [A, B; zeros(1,5), -1/tau];  Bc = [zeros(5,1); 1/tau];          % airplane + servo
M  = expm([Ac, Bc; zeros(1,7)]*Ts);
Ad = M(1:6,1:6);  Bd = M(1:6,7);
n  = 7 + d;                                            % z = [airplane(5); servo; integrator; delay line(d)]
c  = zeros(1,n);                                       % elevator command computed at this sample (theta_ref = 0)
c(4) = -s*fh.Kp;  c(3) = -s*fh.Kq;  c(7) = s*fh.Ki;    % (integrator output is used before this sample is added,
F  = zeros(n);  G = zeros(n,1);
F(1:6,1:6) = Ad;  G(1:6) = Bd;
F(7,7) = 1;  F(7,4) = -Ts;                             % integrator: integ = integ - theta*Ts
F(8,:) = c;
for j = 2:d, F(7 + j, 6 + j) = 1; end
Sa = zeros(1,n);  Sa(7 + d) = 1;                       % the command that is applied now
r.maxpole = max(abs(eig(F + G*Sa)));

w  = logspace(-3, log10(pi/Ts), 8000).';
L  = zeros(size(w));  I = eye(n);
for i = 1:numel(w)
    L(i) = -Sa*((exp(1j*w(i)*Ts)*I - F)\G);
end
mag = abs(L);  ph = unwrap(angle(L));
PM = Inf;  wc = NaN;
for i = find((mag(1:end-1) - 1).*(mag(2:end) - 1) <= 0).'
    t  = (1 - mag(i))/(mag(i+1) - mag(i));
    pm = rad2deg(mod(ph(i) + t*(ph(i+1) - ph(i)) + pi, 2*pi) - pi) + 180;
    if pm > 180, pm = pm - 360; end
    if abs(pm) < abs(PM), PM = pm;  wc = w(i) + t*(w(i+1) - w(i)); end
end
GM_up = Inf;  GM_dn = -Inf;
xx = (ph + pi)/(2*pi);
for i = find(floor(xx(1:end-1)) ~= floor(xx(2:end))).'
    kx = max(floor(xx(i)), floor(xx(i+1)));
    t  = (kx - xx(i))/(xx(i+1) - xx(i));
    gm = -20*log10(mag(i) + t*(mag(i+1) - mag(i)));
    if gm >= 0, GM_up = min(GM_up, gm); else, GM_dn = max(GM_dn, gm); end
end
r.PM = PM;  r.wc = wc;  r.GM_up = GM_up;  r.GM_dn = GM_dn;
end
