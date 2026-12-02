function out = robot_rules_ref(R)
% robot_rules_ref  Plain-MATLAB version of the robot's per-frame decision logic
%   (src/obstacle_challenge/rules.py: count_turns + the RULES priority list),
%   run over one recorded log from load_robot_log. It is the reference the
%   Stateflow chart (build_robot_rules_chart.m) is checked against.
%
%   Rule priority, as in rules.py RULES:
%     1. rule_close_block  a pillar in the close ROI (magenta only after 5 s)
%     2. rule_red          the target pillar is red
%     3. rule_green        the target pillar is green
%     4. rule_wall_follow  otherwise
%
%   Turn counting (count_turns): a turn = orange seen on the last 2 of 3
%   frames after a frame without it, then ignored for the cooldown. The robot
%   loop runs at 56 fps but records every 2nd frame, so the cooldown of
%   60 robot frames (ORANGE_COOLDOWN_FRAMES = 30/SPED) is 30 recorded frames.

P = rules_params();
n = numel(R.F);
out.rule  = zeros(n,1);
out.turns = zeros(n,1);

hist = false(1, P.HISTORY);
cooldown = 0;
turns = 0;
for i = 1:n
    % count_turns
    hist = [hist(2:end), R.orange(i) > 0];
    if cooldown > 0
        cooldown = cooldown - 1;
    elseif ~hist(1) && sum(hist) == P.HISTORY - 1
        turns = turns + 1;
        cooldown = P.COOLDOWN_REC;
    end
    out.turns(i) = turns;

    % RULES, first that answers wins
    cc = R.close_code(i);
    if cc > 0 && (cc < 3 || R.t(i) > P.MAGENTA_AFTER_S)
        out.rule(i) = 3 + cc;              % close:red / close:green / close:magenta
    elseif R.target(i) == 1
        out.rule(i) = 2;                   % red
    elseif R.target(i) == 2
        out.rule(i) = 3;                   % green
    else
        out.rule(i) = 1;                   % wall
    end
end
end
