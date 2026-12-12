%% firehawk_aero_report.m
% Prints geometry -> neutral point -> derivatives -> poles from firehawk_plant,
% then sweeps the CG to show where the airframe goes unstable.

clear fh; firehawk_params;
a = fh.aero;

fprintf('\n--- Geometry ---\n');
fprintf('Wing area S          %7.3f m^2\n', a.S);
fprintf('Mean aero chord MAC  %7.3f m\n',   a.cbar);
fprintf('Aspect ratio AR      %7.2f\n',     a.AR);
fprintf('Tail volume coeff VH %7.3f\n',     a.VH);
fprintf('Stall speed (CLmax %.2f) %4.1f m/s\n', fh.CLmax, sqrt(2*fh.mass*9.81/(fh.rho*a.S*fh.CLmax)));

fprintf('\n--- Stability ---\n');
fprintf('Neutral point        %7.3f m from nose  (%.2f in)\n', a.x_np, a.x_np/0.0254);
fprintf('CG                   %7.3f m from nose  (%.2f in)\n', fh.x_cg, fh.x_cg/0.0254);
fprintf('Static margin        %+6.1f %% MAC   (negative = unstable)\n', 100*a.SM);

fprintf('\n--- Coefficients at V = %.1f m/s ---\n', fh.V);
fprintf('Trim CL              %7.3f\n', a.CL0);
fprintf('Trim CD              %7.4f   (L/D = %.1f)\n', a.CD, a.CL0/a.CD);
fprintf('CL_alpha             %7.3f /rad\n', a.CLa);
fprintf('Cm_alpha             %+7.3f /rad   (positive = unstable)\n', a.CMa);
fprintf('Cm_q                 %7.2f\n', a.CMq);
fprintf('Cm_de                %7.3f /rad\n', a.CMde);
fprintf('Elevator tau         %7.3f\n', a.tau_e);

fprintf('\n--- Dimensional derivatives (used in the A matrix) ---\n');
fprintf('M_alpha  %+8.2f 1/s^2\nM_q      %+8.2f 1/s\nM_de     %+8.2f 1/s^2\nZ_alpha/V %+7.2f 1/s\n', ...
        a.Ma, a.Mq, a.Mde, a.Za);

p = eig(fh.A_sp);
fprintf('\nOpen-loop poles: %s\n', mat2str(p.', 3));

%% CG sweep: where does the aircraft go unstable?
xcg = linspace(a.x_np - 0.04, a.x_np + 0.04, 41);
maxRe = zeros(size(xcg));
for i = 1:numel(xcg)
    f = fh; f.x_cg = xcg(i);
    A = firehawk_plant(f);
    maxRe(i) = max(real(eig(A)));
end
f1 = figure('Name', 'CG sweep', 'Position', [100 100 900 520]);
plot(xcg/0.0254, maxRe, 'LineWidth', 1.8); grid on; hold on;
xline(a.x_np/0.0254, '--', sprintf('Neutral point (%.2f in)', a.x_np/0.0254));
xline(fh.x_cg/0.0254, ':', sprintf('Target CG (%.2f in)', fh.x_cg/0.0254), 'LabelHorizontalAlignment', 'left');
yline(0, '-');
xlabel('CG position, measured back from the nose [in]');
ylabel('Growth rate of the fastest natural motion [1/s]');
title({'FireHawk stability vs. CG position (no autopilot)', ...
       'Above zero the aircraft is unstable on its own. Behind the neutral point it needs the autopilot.'});
firehawk_savefig(f1, 'cg_sweep');
