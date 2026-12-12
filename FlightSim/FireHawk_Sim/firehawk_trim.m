function tr = firehawk_trim(fh, V)
%FIREHAWK_TRIM  Steady level flight at airspeed V.
%   tr = firehawk_trim(fh, V)
%   Solves for alpha, elevator, throttle and prop speed with a damped Newton method.
%   tr.ok is false if it needs more than full throttle.
%
%   tr fields: V, alpha, theta, de, thr, w, rpm, x0, thrust, P_batt, iterations, residual, ok

if nargin < 2, V = fh.V; end

% Starting guess: lift = weight, moment = 0, prop at ~5000 rpm
CLreq = fh.mass*9.81/(0.5*fh.rho*V^2*fh.aero.S);
if CLreq > fh.CLmax
    % Below stall speed: no angle of attack can hold the plane up.
    tr = struct('V', V, 'alpha', NaN, 'theta', NaN, 'de', NaN, 'thr', NaN, 'w', NaN, ...
                'rpm', NaN, 'x0', NaN(7,1), 'thrust', NaN, 'P_batt', NaN, ...
                'iterations', 0, 'residual', Inf, 'ok', false);
    warning('FireHawk:stall', '%.1f m/s is below stall: needs CL = %.2f, max is %.2f.', ...
            V, CLreq, fh.CLmax);
    return
end
z = [fh.alpha0L + CLreq/fh.aero.CLa; 0; 0.6; 5000*2*pi/60];   % [alpha; de; thr; w]

res = @(z) residual(z, V, fh);
for it = 1:30
    F  = res(z);
    Jm = zeros(4);
    for j = 1:4
        dz = zeros(4,1); dz(j) = 1e-6*max(1, abs(z(j)));
        Jm(:,j) = (res(z + dz) - F) / dz(j);
    end
    step = Jm\F;
    % Damped Newton: limit each step so throttle, prop speed and alpha
    % can't jump to unrealistic values on early iterations.
    step = step / max([1, abs(step(3))/0.2, abs(step(4))/200, abs(step(1))/0.1]);
    z = z - step;
    if norm(res(z)) < 1e-10, break; end
end

tr.V     = V;
tr.alpha = z(1);
tr.theta = z(1);                 % level flight: pitch = angle of attack
tr.de    = z(2);
tr.thr   = z(3);
tr.w     = z(4);
tr.rpm   = z(4)*60/(2*pi);
tr.x0    = [V; z(1); 0; z(1); 0; 0; z(4)];
[~, aux] = firehawk_eom(tr.x0, tr.de, tr.thr, fh);
tr.thrust     = aux(1);
tr.P_batt     = aux(2);
tr.iterations = it;
tr.residual   = norm(res(z));
tr.ok = tr.residual < 1e-6 && tr.thr > 0 && tr.thr <= 1 && abs(tr.de) < fh.de_max;
end

function F = residual(z, V, fh)
x = [V; z(1); 0; z(1); 0; 0; z(4)];
xd = firehawk_eom(x, z(2), z(3), fh);
F = [xd(1); xd(2)*V; xd(3); xd(7)/100];      % scaled so all are similar size
end
