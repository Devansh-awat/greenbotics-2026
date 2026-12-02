function results = build_robot_rules_chart()
% build_robot_rules_chart  Stateflow chart of the REAL robot's per-frame
%   decision logic, checked frame by frame against real robot runs.
%
%   The chart holds the state logic of src/obstacle_challenge/rules.py:
%     HISTORY  the last three orange-line detections (count_turns memory)
%     TURNS    the turn counter with its cooldown (count_turns)
%     RULES    which rule drives the robot this frame, in the RULES
%              priority order: close pillar > red > green > wall follow
%
%   Inputs, one value per recorded frame, come from the robot's own logs
%   (test/run_logs/*/raw.mp4.overlay.jsonl) through load_robot_log.m:
%     close_code  0 none, 1 red, 2 green, 3 magenta (pillar in the close ROI)
%     target      0 none, 1 red, 2 green (pillar picked by pick_target_block)
%     orange      1 if an orange line is detected
%     t           seconds into the run
%   Outputs: rule_id (see rule_names.m) and turns.
%
%   The script builds the model, runs every recorded run through it, and
%   compares the chart with (a) what the robot logged on the same frame and
%   (b) the plain-MATLAB reference robot_rules_ref.m. Requires Simulink and
%   Stateflow:  >> build_robot_rules_chart

assert(license('test','Simulink') && license('test','Stateflow'), ...
    'build_robot_rules_chart needs Simulink and Stateflow licences.');

here = fileparts(mfilename('fullpath'));
addpath(here);
P    = rules_params();
mdl  = 'robot_rules_chart';
slx  = fullfile(here, [mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(slx, 'file'), delete(slx); end

%% ── Model and chart ─────────────────────────────────────────────────────
new_system(mdl);
chartName = 'Robot Decision Logic';
chartBlk  = [mdl '/' chartName];
add_block('sflib/Chart', chartBlk, 'Position', [300 40 560 300]);
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', chartBlk);
ch.ActionLanguage = 'MATLAB';
ch.Decomposition  = 'PARALLEL_AND';
try
    ch.UserSpecifiedStateTransitionExecutionOrder = true;
catch
end

inNames = {'close_code', 'target', 'orange', 't'};
for k = 1:numel(inNames)
    d = addData(ch, inNames{k}, 'Input'); d.Port = k;
end
outNames = {'rule_id', 'turns'};
for k = 1:numel(outNames)
    d = addData(ch, outNames{k}, 'Output', '0'); d.Port = k;
end
addData(ch, 'o0', 'Local', '0');
addData(ch, 'o1', 'Local', '0');
addData(ch, 'o2', 'Local', '0');
addData(ch, 'close_ok', 'Local', '0');
addData(ch, 'MAGENTA_AFTER_S', 'Constant', num2str(P.MAGENTA_AFTER_S));

%% ── Parallel states (run in this order every frame) ─────────────────────
hist = addState(ch, sprintf(['HISTORY\n' ...
    'en, du: o0 = o1; o1 = o2; o2 = orange;\n' ...
    'close_ok = double(close_code > 0 && (close_code < 3 || t > MAGENTA_AFTER_S));']), ...
    [30 30 520 110]);
turnsS = addState(ch, 'TURNS', [30 180 520 230]);
rules  = addState(ch, 'RULES', [600 30 700 540]);
setOrder(hist, 1); setOrder(turnsS, 2); setOrder(rules, 3);

% TURNS: count_turns
cnt = addState(turnsS, 'COUNTING', [70 250 150 70]);
cool = addState(turnsS, 'COOLDOWN', [340 250 150 70]);
addDefault(turnsS, cnt);
addTrans(turnsS, cnt, cool, '[o0 == 0 && o1 + o2 == 2]{turns = turns + 1;}', [], 2, 10, [150 222]);
addTrans(turnsS, cool, cnt, sprintf('[after(%d, tick)]', P.COOLDOWN_REC), [], 8, 4, [235 335]);

% RULES: decided afresh on every frame, as in rules.py decide(): each state
% leaves through the junction J every frame, and J picks the first rule that
% answers (close pillar > red > green > wall).
cl = addState(rules, sprintf('CLOSE\nen: rule_id = 3 + close_code;'), [650  70 250 80]);
rd = addState(rules, sprintf('RED\nen: rule_id = 2;'),                     [650 200 250 80]);
gr = addState(rules, sprintf('GREEN\nen: rule_id = 3;'),                   [650 330 250 80]);
wl = addState(rules, sprintf('WALL\nen: rule_id = 1;'),                    [650 460 250 80]);

j = Stateflow.Junction(rules);
j.Position.Center = [1150 305];
j.Position.Radius = 7;
d0 = Stateflow.Transition(rules);
d0.Destination = j;
d0.SourceEndpoint = [1150 250];
try, d0.Midpoint = [1150 275]; catch, d0.MidPoint = [1150 275]; end

S = {cl, rd, gr, wl};
G = {'[close_ok]', '[target == 1]', '[target == 2]', ''};
for a = 1:4
    p = S{a}.Position;
    % back to J on every frame (upper right of the state)
    t = Stateflow.Transition(rules);
    t.Source = S{a}; t.Destination = j; t.SourceOClock = 2;
    % J -> state, in priority order (lower right of the state)
    t2 = addTrans(rules, j, S{a}, G{a}, a);
    t2.DestinationOClock = 4;
    lp = t2.LabelPosition; lp(1:2) = [p(1) + p(3) + 25, p(2) + p(4) - 18]; t2.LabelPosition = lp;
end

%% ── Ports and solver: one model step per recorded frame ─────────────────
for k = 1:numel(inNames)
    y0 = 40 + 50*(k-1);
    add_block('simulink/Sources/In1', [mdl '/' inNames{k}], ...
        'Position', [120 y0 150 y0+14], 'SampleTime', '1', ...
        'PortDimensions', '1', 'OutDataTypeStr', 'double');
    add_line(mdl, [inNames{k} '/1'], sprintf('%s/%d', chartName, k));
end
for k = 1:numel(outNames)
    y0 = 100 + 80*(k-1);
    add_block('simulink/Sinks/Out1', [mdl '/' outNames{k}], 'Position', [700 y0 730 y0+14]);
    add_line(mdl, sprintf('%s/%d', chartName, k), [outNames{k} '/1']);
end
set_param(mdl, 'Solver', 'FixedStepDiscrete', 'FixedStep', '1', ...
    'SaveTime', 'on', 'SaveOutput', 'on', 'SaveFormat', 'Array', ...
    'ReturnWorkspaceOutputs', 'on');
save_system(mdl, slx);

%% ── Replay every recorded run through the chart ─────────────────────────
logs = dir(fullfile(here, '..', '..', 'test', 'run_logs', '*', 'raw.mp4.overlay.jsonl'));
names = rule_names();
results = struct('run',{},'frames',{},'rule_vs_log',{},'rule_vs_log_no_hold',{}, ...
                 'turns_vs_log',{},'chart_vs_ref',{},'final_turns',{},'logged_turns',{});
fid = fopen(fullfile(here, 'check_results.txt'), 'w');
pr = @(varargin) fprintf_both(fid, varargin{:});
pr('Stateflow chart vs real robot logs (%s)\n\n', datestr(now, 'yyyy-mm-dd'));
for r = 1:numel(logs)
    R = load_robot_log(fullfile(logs(r).folder, logs(r).name));
    n = numel(R.F);
    U = [R.close_code, R.target, R.orange, R.t];
    simIn = Simulink.SimulationInput(mdl);
    simIn = simIn.setModelParameter('StopTime', num2str(n-1));
    simIn = simIn.setExternalInput([(0:n-1)', U]);
    out = sim(simIn);
    rule_chart  = out.yout(1:n, 1);
    turns_chart = out.yout(1:n, 2);
    ref = robot_rules_ref(R);

    isHold = R.rule >= 7;                  % surprise-rule test code, not in rules.py
    [~, runName] = fileparts(logs(r).folder);
    k = numel(results) + 1;
    results(k).run    = runName;
    results(k).frames = n;
    results(k).rule_vs_log         = mean(rule_chart == R.rule);
    results(k).rule_vs_log_no_hold = mean(rule_chart(~isHold) == R.rule(~isHold));
    results(k).turns_vs_log  = mean(turns_chart == R.turns);
    results(k).chart_vs_ref  = mean(rule_chart == ref.rule & turns_chart == ref.turns);
    results(k).final_turns   = turns_chart(end);
    results(k).logged_turns  = R.turns(end);

    pr('Run %s (%s), %d recorded frames\n', runName, R.direction, n);
    pr('  rule: chart = robot on %.1f%% of frames (%.1f%% without the %d surprise-rule "hold" frames)\n', ...
        100*results(k).rule_vs_log, 100*results(k).rule_vs_log_no_hold, sum(isHold));
    pr('  turns: chart = robot on %.1f%% of frames, final %d (robot %d)\n', ...
        100*results(k).turns_vs_log, results(k).final_turns, results(k).logged_turns);
    pr('  chart = MATLAB reference on %.1f%% of frames\n', 100*results(k).chart_vs_ref);
    bad = find(rule_chart ~= R.rule & ~isHold);
    if ~isempty(bad)
        pr('  frames where the chart and the robot chose a different rule:\n');
        for b = bad(:)'
            pr('    frame %d (robot frame %d): robot %s, chart %s\n', b, R.F(b), ...
                names{R.rule(b)+1}, names{rule_chart(b)+1});
        end
    end
    pr('\n');

    save_timeline_plot(here, runName, R, rule_chart, turns_chart, isHold);
end
tot  = sum([results.frames]);
w    = [results.frames] / tot;
pr('ALL RUNS: %d frames. Rule agreement %.1f%% (%.1f%% without hold frames), turn agreement %.1f%%, chart = reference %.1f%%\n', ...
    tot, 100*sum(w.*[results.rule_vs_log]), 100*sum(w.*[results.rule_vs_log_no_hold]), ...
    100*sum(w.*[results.turns_vs_log]), 100*sum(w.*[results.chart_vs_ref]));
fclose(fid);

%% ── Picture of the chart ────────────────────────────────────────────────
open_system(chartBlk);
try
    sfprint(chartBlk, 'png', fullfile(here, 'robot_rules_chart.png'));
catch err
    fprintf('Could not export the chart picture (%s).\n', err.message);
end
save_system(mdl, slx);
end

%% ── Local helpers ───────────────────────────────────────────────────────
function save_timeline_plot(here, runName, R, rule_chart, turns_chart, isHold)
f = figure('Visible', 'off', 'Position', [100 100 1100 420]);
names = rule_names();
subplot(2,1,1); hold_on = isHold;
h = gobjects(0);
h(end+1) = stairs(R.rule, 'Color', [0.2 0.2 0.2], 'LineWidth', 2.5); hold on;
h(end+1) = stairs(rule_chart, 'Color', [0.1 0.6 0.9], 'LineWidth', 1.2);
lab = {'robot (logged)', 'Stateflow chart'};
if any(hold_on)
    h(end+1) = plot(find(hold_on), R.rule(hold_on), '.', 'Color', [0.9 0.5 0.1], 'MarkerSize', 8);
    lab{end+1} = 'surprise-rule hold (not modelled)';
end
bad = find(rule_chart ~= R.rule & ~hold_on);
if ~isempty(bad)
    h(end+1) = plot(bad, R.rule(bad), 'rx', 'MarkerSize', 7, 'LineWidth', 1.2);
    lab{end+1} = 'different';
end
used = unique([R.rule; rule_chart]);
set(gca, 'YTick', used, 'YTickLabel', names(used+1)); ylim([min(used)-0.5, max(used)+0.5]);
legend(h, lab, 'Location', 'eastoutside');
title(sprintf('Run %s: rule chosen on each recorded frame', runName), 'Interpreter', 'none');
subplot(2,1,2);
stairs(R.turns, 'Color', [0.2 0.2 0.2], 'LineWidth', 2.5); hold on;
stairs(turns_chart, 'Color', [0.1 0.6 0.9], 'LineWidth', 1.2);
legend({'robot (logged)', 'Stateflow chart'}, 'Location', 'eastoutside');
ylabel('turns'); xlabel('recorded frame (every 2nd robot frame)');
exportgraphics(f, fullfile(here, ['timeline_' runName '.png']), 'Resolution', 110);
close(f);
end

function fprintf_both(fid, varargin)
fprintf(varargin{:});
fprintf(fid, varargin{:});
end

function setOrder(s, k)
try, s.ExecutionOrder = k; catch, end
end

function d = addData(ch, name, scope, init)
d = Stateflow.Data(ch);
d.Name = name; d.Scope = scope; d.DataType = 'double';
d.Props.Array.Size = '1';
if nargin > 3, d.Props.InitialValue = init; end
end

function s = addState(parent, label, pos)
s = Stateflow.State(parent);
s.LabelString = label;
s.Position = pos;
end

function t = addTrans(parent, src, dst, label, order, srcClock, dstClock, labelXY)
t = Stateflow.Transition(parent);
t.Source = src; t.Destination = dst; t.LabelString = label;
if nargin > 4 && ~isempty(order), t.ExecutionOrder = order; end
if nargin > 6
    t.SourceOClock = srcClock; t.DestinationOClock = dstClock;
end
if nargin > 7
    lp = t.LabelPosition; lp(1:2) = labelXY; t.LabelPosition = lp;
end
end

function addDefault(parent, dst)
p = dst.Position;
t = Stateflow.Transition(parent);
t.Destination = dst; t.DestinationOClock = 0;
xs = p(1) + p(3)/2;
t.SourceEndpoint = [xs, p(2) - 30];
try, t.Midpoint = [xs, p(2) - 15]; catch, t.MidPoint = [xs, p(2) - 15]; end
end
