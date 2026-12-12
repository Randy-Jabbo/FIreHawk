%% firehawk_run_all.m
% Runs every check and saves the printed output to firehawk_results.txt.
% Graphs go to graphs/. firehawk_sitl is not included (needs ArduPlane in WSL).

diary off
if exist('firehawk_results.txt', 'file'), delete('firehawk_results.txt'); end
diary('firehawk_results.txt');
close all                % graphs are already saved in graphs/
fprintf('FireHawk check run\n');
try
    fprintf('\n\n########## firehawk_aero_report ##########\n');       firehawk_aero_report
    fprintf('\n\n########## firehawk_block1_analysis ##########\n');  close all;   firehawk_block1_analysis
    fprintf('\n\n########## firehawk_power ##########\n');  close all;             firehawk_power
    fprintf('\n\n########## firehawk_nonlinear_check ##########\n');  close all;   firehawk_nonlinear_check
    fprintf('\n\n########## firehawk_tecs_check ##########\n');  close all;        firehawk_tecs_check
    fprintf('\n\n########## firehawk_launch_check ##########\n');  close all;      firehawk_launch_check
    fprintf('\n\n########## firehawk_servo_compare ##########\n');  close all;     firehawk_servo_compare
    fprintf('\n\n########## firehawk_wind_check ##########\n');  close all;        firehawk_wind_check
    fprintf('\n\n########## firehawk_noise_check ##########\n');  close all;       firehawk_noise_check
    fprintf('\n\n########## firehawk_sim_gust_check ##########\n');  close all;    firehawk_sim_gust_check
    fprintf('\n\n########## firehawk_lat_report ##########\n');  close all;         firehawk_lat_report
    fprintf('\n\n########## firehawk_turn_check ##########\n');  close all;         firehawk_turn_check
    fprintf('\n\n########## firehawk_landing_check ##########\n');  close all;      firehawk_landing_check
    fprintf('\n\nAll checks finished. Results saved in firehawk_results.txt\n');
catch run_err
    fprintf('\n\nSTOPPED WITH AN ERROR: %s\n', run_err.message);
    for run_k = 1:numel(run_err.stack)
        fprintf('   in %s, line %d\n', run_err.stack(run_k).name, run_err.stack(run_k).line);
    end
end
diary off
