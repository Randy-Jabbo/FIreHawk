function r = firehawk_lat_loop(fh, A, B, s, brk)
%FIREHAWK_LAT_LOOP  Stability margins of the digital roll/yaw loop. No toolbox needed.
%   r = firehawk_lat_loop(fh, A, B, s, brk)
%
%   A, B   from firehawk_lat_plant at the speed being checked
%   s      gain scale at that speed
%   brk    loop to open: 'aileron' or 'rudder' (the other stays closed)
%
%   da = s*( Kphi*(phi_ref - phi) - Kp_roll*p )
%   dr = -s*Kr_yaw*r_w + K_ari*da,   r_w = washed-out yaw rate
%   Computed every fh.Ts, applied fh.delaySamples later, held, through a servo lag.
%   Opening 'aileron' also opens the rudder mix path.
%
%   r.PM [deg], r.wc [rad/s], r.GM_up, r.GM_dn [dB], r.maxpole (< 1 = stable)

Ts = fh.Ts;  d = max(1, round(fh.delaySamples));  tau = fh.tau_servo;
al = fh.tau_wash/(fh.tau_wash + Ts);                   % washout: r_w[k] = al*(r_w[k-1] + r[k] - r[k-1])

% Continuous part: airplane + two servos, inputs = the two servo commands (held between samples)
Ac = [A, B; zeros(2,4), -eye(2)/tau];
Bc = [zeros(4,2); eye(2)/tau];
M  = expm([Ac, Bc; zeros(2,8)]*Ts);
Ad = M(1:6,1:6);  Bd = M(1:6,7:8);

% Controller as matrices. State z = [xc(6); rw_prev; r_prev; delay line (2*d)]
n  = 8 + 2*d;
e3 = zeros(1,n);  e3(3) = 1;                           % picks out yaw rate
rw = al*e3;  rw(7) = al;  rw(8) = -al;                 % r_w[k] as a row acting on z[k]
ca = zeros(1,n);  ca(4) = -s*fh.Kphi;  ca(2) = -s*fh.Kp_roll;      % aileron command computed now
cr = -s*fh.Kr_yaw*rw;                                  % rudder command computed now
ia = 8 + 2*(d-1) + 1;  ir = ia + 1;                    % the delay line's oldest entries = what is applied now
F  = zeros(n);  G = zeros(n,2);                        % z[k+1] = F*z[k] + G*[ua; ur] applied
F(1:6,1:6) = Ad;  G(1:6,:) = Bd;
F(7,:) = rw;  F(8,:) = e3;
F(9,:) = ca;  F(10,:) = cr;
for j = 2:d
    F(8 + 2*(j-1) + 1, 8 + 2*(j-2) + 1) = 1;
    F(8 + 2*(j-1) + 2, 8 + 2*(j-2) + 2) = 1;
end
Sa = zeros(1,n);  Sa(ia) = 1;  Sr = zeros(1,n);  Sr(ir) = 1;       % applied commands, read from the delay line

Ga  = G(:,1) + fh.K_ari*G(:,2);                        % roll command drives the aileron and, through the mix, the rudder
Fcl = F + Ga*Sa + G(:,2)*Sr;                           % both loops closed
r.maxpole = max(abs(eig(Fcl)));

if strcmp(brk, 'aileron')
    Fo = F + G(:,2)*Sr;  Go = Ga;  Co = Sa;            % yaw damper closed, roll command opened
else
    Fo = F + Ga*Sa;  Go = G(:,2);  Co = Sr;
end
w  = logspace(-3, log10(pi/Ts), 8000).';
L  = zeros(size(w));
I  = eye(n);
for i = 1:numel(w)
    L(i) = -Co*((exp(1j*w(i)*Ts)*I - Fo)\Go);          % loop gain (negative feedback convention)
end
mag = abs(L);  ph = unwrap(angle(L));
% Gain crossovers -> phase margin
PM = Inf;  wc = NaN;
for i = find((mag(1:end-1) - 1).*(mag(2:end) - 1) <= 0).'
    t = (1 - mag(i))/(mag(i+1) - mag(i));
    p = ph(i) + t*(ph(i+1) - ph(i));
    pm = rad2deg(mod(p + pi, 2*pi) - pi) + 180;        % distance to -180 deg, wrapped to (0, 360]
    if pm > 180, pm = pm - 360; end
    if abs(pm) < abs(PM), PM = pm;  wc = w(i) + t*(w(i+1) - w(i)); end
end
% Phase crossovers (phase = -180 deg + k*360) -> gain margins
GM_up = Inf;  GM_dn = -Inf;
x = (ph + pi)/(2*pi);                                  % integer when the phase is at -180 + k*360
for i = find(floor(x(1:end-1)) ~= floor(x(2:end))).'
    kx = max(floor(x(i)), floor(x(i+1)));
    t  = (kx - x(i))/(x(i+1) - x(i));
    gm = -20*log10(mag(i) + t*(mag(i+1) - mag(i)));
    if gm >= 0, GM_up = min(GM_up, gm); else, GM_dn = max(GM_dn, gm); end
end
r.PM = PM;  r.wc = wc;  r.GM_up = GM_up;  r.GM_dn = GM_dn;
end
