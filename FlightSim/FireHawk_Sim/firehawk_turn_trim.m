function tr = firehawk_turn_trim(fh, V, phi)
%FIREHAWK_TURN_TRIM  Steady level coordinated turn at airspeed V and bank phi.
%   tr = firehawk_turn_trim(fh, V, phi)
%   phi = 0 gives the same answer as firehawk_trim.
%
%   tr fields: V, phi, alpha, theta, de, thr, w, q (steady body pitch rate), n (g load),
%              x0, residual, ok
if nargin < 3, phi = 0; end
n   = 1/cos(phi);
CLr = n*fh.mass*9.81/(0.5*fh.rho*V^2*fh.aero.S);
al0 = fh.alpha0L + (CLr - fh.flap*fh.flap_dCL - fh.brake*fh.brake_dCL)/fh.aero.CLa;
z = [al0; 0; 0.6; 5000*2*pi/60; al0];                  % [alpha; elevator; throttle; prop speed; pitch angle]
for it = 1:40
    F = turn_res(z, V, phi, fh);  J = zeros(5);
    for j = 1:5
        dz = zeros(5,1);  dz(j) = 1e-6*max(1, abs(z(j)));
        J(:,j) = (turn_res(z + dz, V, phi, fh) - F)/dz(j);
    end
    st = J\F;
    st = st/max([1, abs(st(3))/0.2, abs(st(4))/200, abs(st(1))/0.1, abs(st(5))/0.1]);
    z = z - st;
    if norm(turn_res(z, V, phi, fh)) < 1e-10, break, end
end
tr.V = V;  tr.phi = phi;  tr.alpha = z(1);  tr.de = z(2);  tr.thr = z(3);  tr.w = z(4);  tr.theta = z(5);
tr.q  = 9.81*sin(phi)*tan(phi)*cos(z(5))/V;
tr.n  = n;
tr.x0 = [V; z(1); tr.q; z(5); 0; 0; z(4)];
tr.residual = norm(turn_res(z, V, phi, fh));
tr.ok = tr.residual < 1e-6 && tr.thr > 0 && tr.thr <= 1 && abs(tr.de) < fh.de_max;
end

function F = turn_res(z, V, phi, fh)
q  = 9.81*sin(phi)*tan(phi)*cos(z(5))/V;               % body pitch rate that keeps the pitch angle steady in the turn
x  = [V; z(1); q; z(5); 0; 0; z(4)];
xd = firehawk_eom_wind(x, z(2), z(3), fh, zeros(5,1), [phi; 0]);
F  = [xd(1); xd(2)*V; xd(3); xd(7)/100; xd(5)];
end
