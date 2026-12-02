function P = rules_params()
% rules_params  Values from src/obstacle_challenge/tuning.py used by the
%   decision logic, in one place for the MATLAB reference and the chart.
P.HISTORY         = 3;     % ORANGE_DETECTION_HISTORY_LENGTH
P.COOLDOWN_ROBOT  = 60;    % ORANGE_COOLDOWN_FRAMES = 30 / SPED (SPED = 0.5)
P.RECORD_EVERY    = 2;     % VIDEO_EVERY_N: the robot logs every 2nd frame
P.COOLDOWN_REC    = P.COOLDOWN_ROBOT / P.RECORD_EVERY;
P.MAGENTA_AFTER_S = 5.0;   % CLOSE_SWERVE['magenta']['after_s']
end
