function ok = run_all_checks(full)
% run_all_checks  Re-run every check in this report and print PASS / FAIL.
%
%   run_all_checks        quick set, about 3 minutes in MATLAB R2026b
%   run_all_checks(true)  also re-runs all 64 sim-vs-real runs (about 5 more)
%
%   Each check compares a freshly computed result with the number written in
%   README.md, so a change that alters a reported result shows up here.
%   The Stateflow checks need Simulink and Stateflow; without them they are
%   reported as SKIP and the rest still run.

if nargin < 1, full = false; end
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'obstacle_challenge'), fullfile(root, 'robot_logic'), ...
        fullfile(root, 'motor_model'), fullfile(root, 'stateflow'));
haveSF = license('test', 'Simulink') && license('test', 'Stateflow') && ...
         ~isempty(ver('simulink'));
res = {};

%% 1. Robot decision logic (plain MATLAB) vs the robot's own logs
logs = dir(fullfile(root, '..', 'test', 'run_logs', '*', 'raw.mp4.overlay.jsonl'));
nOk = 0; nAll = 0; turnsOk = true;
for k = 1:numel(logs)
    R = load_robot_log(fullfile(logs(k).folder, logs(k).name));
    o = robot_rules_ref(R);
    keep = R.rule < 7;                        % leave out surprise-rule "hold" frames
    nOk = nOk + sum(o.rule(keep) == R.rule(keep));
    nAll = nAll + sum(keep);
    turnsOk = turnsOk && o.turns(end) == R.turns(end);
end
pct = 100 * nOk / nAll;
res(end+1,:) = {sprintf('Robot logic vs robot logs: rule %.1f%% (README 99.4%%), final turns match', pct), ...
                abs(pct - 99.4) < 0.05 && turnsOk};

%% 2. Stateflow chart of the robot logic vs the logs
if haveSF
    old = pwd; cd(fullfile(root, 'robot_logic'));
    c = onCleanup(@() cd(old));
    r = evalc_results(@() build_robot_rules_chart());
    w = [r.frames] / sum([r.frames]);
    p = 100 * sum(w .* [r.rule_vs_log_no_hold]);
    res(end+1,:) = {sprintf('Stateflow robot chart vs logs: rule %.1f%%, chart = reference on every frame', p), ...
                    abs(p - 99.4) < 0.05 && all([r.chart_vs_ref] == 1)};
    close_system('robot_rules_chart', 0);
    clear c
else
    res(end+1,:) = {'Stateflow robot chart vs logs', []};
end

%% 3. Stateflow chart of the simulator, scripted scenario (14 checks)
if haveSF
    old = pwd; cd(fullfile(root, 'stateflow'));
    txt = evalc('build_state_machine');
    cd(old);
    t = regexp(txt, 'RESULT: (\d+) / (\d+)', 'tokens', 'once');
    res(end+1,:) = {sprintf('Stateflow simulator chart: %s / %s transitions', t{1}, t{2}), ...
                    strcmp(t{1}, t{2}) && strcmp(t{2}, '14')};
    close_system('greenbotics_state_machine', 0);
else
    res(end+1,:) = {'Stateflow simulator chart', []};
end

%% 4. Motor feed-forward vs real run data
evalc('M = fit_motor_feedforward();');
res(end+1,:) = {sprintf('Motor feed-forward: held-out RMSE %.1f (fit) / %.1f (robot) %% duty', M.rmse_fit, M.rmse_ff), ...
                abs(M.rmse_fit - 2.9) < 0.05 && abs(M.rmse_ff - 9.3) < 0.05};

%% 5. Simulator on real field layouts: same result as the stored CSV
T = readlines_csv(fullfile(root, 'obstacle_challenge', 'results', 'sim_vs_real_gyro.csv'));
if full, ids = unique(T.id, 'stable'); else, ids = {'C4', 'C18', 'C21', 'M5'}; end
evalc('Rn = compare_real_layouts(ids, ''gyro'');');
same = true;
for k = 1:numel(Rn)
    j = find(strcmp(T.id, Rn(k).id) & strcmp(T.real_dir, Rn(k).real_dir), 1);
    same = same && strcmp(T.sim{j}, Rn(k).sim) && T.reverses(j) == Rn(k).reverses && ...
           T.laps(j) == Rn(k).laps && abs(T.sim_time_s(j) - Rn(k).time) < 0.051;
end
res(end+1,:) = {sprintf('Sim vs real layouts: %d runs reproduce the stored results', numel(Rn)), same};

%% Report
fprintf('\n%-6s %s\n', 'RESULT', 'CHECK');
ok = true;
for k = 1:size(res, 1)
    if isempty(res{k,2}), tag = 'SKIP';
    elseif res{k,2}, tag = 'PASS';
    else, tag = 'FAIL'; ok = false;
    end
    fprintf('%-6s %s\n', tag, res{k,1});
end
if ok, fprintf('\nAll checks passed.\n'); else, fprintf('\nSome checks FAILED.\n'); end
end

function r = evalc_results(fn)
% Run fn quietly and return its output.
r = [];
evalc('r = fn();');
end

function T = readlines_csv(f)
% Minimal CSV reader for sim_vs_real_gyro.csv (quoted fields may hold commas).
L = strsplit(strtrim(fileread(f)), sprintf('\n'));
h = strsplit(strtrim(L{1}), ',');
n = numel(L) - 1;
C = cell(n, numel(h));
for i = 1:n
    parts = split_csv_line(strtrim(L{i+1}));
    C(i, 1:numel(parts)) = parts;
end
for j = 1:numel(h)
    col = C(:, j);
    num = str2double(col);
    if all(~isnan(num)), T.(h{j}) = num; else, T.(h{j}) = col; end
end
end

function parts = split_csv_line(line)
% Split one CSV line on commas that are not inside double quotes.
parts = {}; cur = ''; inq = false;
for ch = line
    if ch == '"'
        inq = ~inq;
    elseif ch == ',' && ~inq
        parts{end+1} = cur; cur = ''; %#ok<AGROW>
    else
        cur(end+1) = ch; %#ok<AGROW>
    end
end
parts{end+1} = cur;
end
