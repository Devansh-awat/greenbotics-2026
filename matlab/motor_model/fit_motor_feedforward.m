function M = fit_motor_feedforward()
% fit_motor_feedforward  Check the drive motor's feed-forward calibration
%   against the motor data the robot logged during real runs.
%
%   src/motors/motor.py holds a wheel at a target rpm with a PI loop on the
%   duty cycle. When the wheel breaks free, the PI integrator is reseeded
%   with a feed-forward estimate of the duty needed to hold that speed:
%       duty_ff = 14.0 + 0.145 * wheel_rpm      (calibrated on 2026-08-05)
%
%   Every ~1.5 s during a run the robot logs a line like
%       rpm target=307.9 (forward) measured=303.7 duty=46.6% applied=FWD 47.2% ...
%   "applied" is the duty the motor driver really got. Taking the lines where
%   the wheel is moving forward and close to its target (|measured - target|
%   < 15 rpm), applied duty vs measured rpm shows the duty the motor really
%   needs at that speed. We fit a line on half of the runs, test it on the
%   other half, and compare both with the robot's feed-forward.
%
%   Data: the 33 obstacle runs of 23 Nov in test/run_logs/. No toolbox needed.

here = fileparts(mfilename('fullpath'));
logs = dir(fullfile(here, '..', '..', 'test', 'run_logs', '*', 'obstacle_output.txt'));
[~, order] = sort({logs.folder});
logs = logs(order);

FF_STATIC = 14.0;  FF_GAIN = 0.145;      % motor.py _RPM_FF_STATIC, _RPM_FF_GAIN
TOL = 15;                                % rpm: "close to target"

rpm = []; duty = []; run = [];
pat = ['rpm target=([\d.]+) \(forward\) measured=([\d.]+) duty=[\d.]+% ' ...
       'applied=FWD ([\d.]+)% broke_free=True'];
for k = 1:numel(logs)
    txt = fileread(fullfile(logs(k).folder, logs(k).name));
    tok = regexp(txt, pat, 'tokens');
    for i = 1:numel(tok)
        v = str2double(tok{i});          % [target measured applied]
        if v(2) > 30 && abs(v(2) - v(1)) < TOL
            rpm(end+1,1)  = v(2); %#ok<AGROW>
            duty(end+1,1) = v(3); %#ok<AGROW>
            run(end+1,1)  = k;    %#ok<AGROW>
        end
    end
end

train = mod(run, 2) == 1;                % odd-numbered runs: fit
test  = ~train;                          % even-numbered runs: held out
A = [ones(sum(train),1), rpm(train)];
c = A \ duty(train);                     % duty = c(1) + c(2) * rpm

pred_fit = c(1) + c(2) * rpm(test);
pred_ff  = FF_STATIC + FF_GAIN * rpm(test);
rmse = @(e) sqrt(mean(e.^2));

M.n_samples   = numel(rpm);
M.n_runs      = numel(unique(run));
M.n_train     = sum(train);
M.n_test      = sum(test);
M.fit_static  = c(1);
M.fit_gain    = c(2);
M.rmse_fit    = rmse(duty(test) - pred_fit);
M.rmse_ff     = rmse(duty(test) - pred_ff);
M.bias_ff     = mean(duty(test) - pred_ff);
M.rpm_p05_p95 = prctile_(rpm, [5 95]);
M.duty300_fit = c(1) + c(2) * 300;
M.duty300_ff  = FF_STATIC + FF_GAIN * 300;

fprintf('Motor feed-forward check: %d samples from %d runs (%d fit, %d held out)\n', ...
    M.n_samples, M.n_runs, M.n_train, M.n_test);
fprintf('  fitted:  duty = %.1f + %.3f * rpm\n', c(1), c(2));
fprintf('  robot:   duty = %.1f + %.3f * rpm  (motor.py, 2026-08-05)\n', FF_STATIC, FF_GAIN);
fprintf('  held-out runs: RMSE fitted %.1f %% duty, robot feed-forward %.1f %% duty (bias %+.1f)\n', ...
    M.rmse_fit, M.rmse_ff, M.bias_ff);
fprintf('  at 300 rpm: fitted %.1f %%, robot feed-forward %.1f %%\n', M.duty300_fit, M.duty300_ff);
fprintf('  data covers %.0f to %.0f rpm (5th-95th percentile)\n', M.rpm_p05_p95);

f = figure('Visible', 'off', 'Position', [100 100 760 440]);
plot(rpm(train), duty(train), 'o', 'Color', [0.55 0.55 0.55]); hold on;
plot(rpm(test), duty(test), 'o', 'Color', [0.1 0.6 0.9], 'MarkerFaceColor', [0.1 0.6 0.9]);
xs = [0 330];
plot(xs, c(1) + c(2)*xs, '-', 'Color', [0.1 0.6 0.9], 'LineWidth', 2);
plot(xs, FF_STATIC + FF_GAIN*xs, '--', 'Color', [0.85 0.3 0.1], 'LineWidth', 2);
grid on; xlim(xs); ylim([0 70]);
xlabel('measured wheel speed (rpm)'); ylabel('duty applied to the motor (%)');
legend({sprintf('fit runs (%d samples)', M.n_train), sprintf('held-out runs (%d samples)', M.n_test), ...
        sprintf('fitted: %.1f + %.3f rpm', c(1), c(2)), ...
        sprintf('robot feed-forward: %.1f + %.3f rpm', FF_STATIC, FF_GAIN)}, 'Location', 'northwest');
title('Duty the motor needed in real runs (23 Nov) vs the robot''s feed-forward');
out = fullfile(here, 'motor_feedforward.png');
try, exportgraphics(f, out, 'Resolution', 110); catch, print(f, out, '-dpng', '-r110'); end
close(f);

fid = fopen(fullfile(here, 'motor_feedforward_results.txt'), 'w');
fprintf(fid, 'samples %d, runs %d, fit %d, held out %d\n', M.n_samples, M.n_runs, M.n_train, M.n_test);
fprintf(fid, 'fitted duty = %.2f + %.4f * rpm\n', c(1), c(2));
fprintf(fid, 'held-out RMSE: fitted %.2f, robot feed-forward %.2f (bias %+.2f) %% duty\n', M.rmse_fit, M.rmse_ff, M.bias_ff);
fprintf(fid, 'at 300 rpm: fitted %.1f %%, robot feed-forward %.1f %%\n', M.duty300_fit, M.duty300_ff);
fprintf(fid, 'rpm 5th-95th percentile: %.0f to %.0f\n', M.rpm_p05_p95);
fclose(fid);
end

function p = prctile_(x, q)
% Percentiles without the Statistics Toolbox (linear interpolation).
x = sort(x(:)); n = numel(x);
p = interp1((0:n-1)/(n-1)*100, x, q);
end
