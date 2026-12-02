function R = load_robot_log(overlay_file)
% load_robot_log  Read one real obstacle run recorded by the robot
%   (obstacle/<run>/raw.mp4.overlay.jsonl, written by main.py -v) and turn it
%   into one row per recorded frame:
%
%     R.F          robot frame number (the robot records every 2nd frame)
%     R.t          seconds into the run, same convention as src/tools/replay.py
%                  (first recorded frame = 6.0 s, robot loop at 56 fps)
%     R.close_code pillar in the close ROI:   0 none, 1 red, 2 green, 3 magenta
%     R.target     pillar chosen to steer around (pick_target_block in
%                  rules.py):                 0 none, 1 red, 2 green
%     R.orange     1 if an orange line was detected on this frame
%     R.rule       rule the ROBOT logged:     see rule_names()
%     R.turns      turn count the ROBOT logged
%     R.angle      steering angle the ROBOT logged (deg)
%
%   Everything here comes from the recording. The two perception steps that
%   rules.py runs before its state logic are ported below (next-straight
%   pillar filter and pick_target_block), using the values in tuning.py.

lines = strsplit(fileread(overlay_file), sprintf('\n'));
lines = lines(~cellfun(@isempty, strtrim(lines)));
n = numel(lines);

R.F = zeros(n,1); R.t = zeros(n,1);
R.close_code = zeros(n,1); R.target = zeros(n,1); R.orange = zeros(n,1);
R.rule = zeros(n,1); R.turns = nan(n,1); R.angle = nan(n,1);
R.direction = '';

F0 = [];
keep = true(n,1);
for i = 1:n
    rec = jsondecode(lines{i});
    dbg = parse_debug(rec.debug);
    if ~isfield(dbg, 'Rule') || ~isfield(dbg, 'F')
        keep(i) = false;           % frames before the control loop starts
        continue;
    end
    R.direction = rec.dir;
    R.F(i) = str2double(dbg.F);
    if isempty(F0), F0 = R.F(i); end
    R.t(i) = 6.0 + (R.F(i) - F0) / 56;
    R.rule(i)  = rule_code(dbg.Rule);
    R.turns(i) = str2double(dbg.Turns);
    R.angle(i) = str2double(dbg.Angle);

    det = rec.det;
    R.orange(i) = ~isempty(det.detected_orange);

    blocks = as_cell(det.detected_blocks);
    keepb = true(1, numel(blocks));
    for k = 1:numel(blocks)
        keepb(k) = ~is_next_straight(blocks{k});
    end
    world = blocks(keepb);

    % rule_close_block: the FIRST pillar in the close ROI
    for k = 1:numel(world)
        if strcmp(world{k}.type, 'close_block')
            R.close_code(i) = colour_code(world{k}.color);
            break;
        end
    end
    R.target(i) = pick_target(world, blocks);
end

f = fieldnames(R);
for k = 1:numel(f)
    if ~ischar(R.(f{k})), R.(f{k}) = R.(f{k})(keep); end
end
end

% ── tuning.py values used by the two perception steps ──────────────────────
function c = K()
c.EDGE_IGNORE_GREEN_MAX_X = 200;
c.EDGE_IGNORE_RED_MIN_X   = 639;
c.EDGE_IGNORE_TOP_PX      = 2;
c.ROI_TOP                 = 80;     % full_frame_roi(2)
c.RED_HANDOFF_X_EDGE      = 0;
c.RED_HANDOFF_Y_EDGE      = 180;
c.RED_HANDOFF_X_CENTER    = 150;
c.RED_HANDOFF_Y_CENTER    = 240;
c.GREEN_HANDOFF_MIN_X     = 500;
c.GREEN_HANDOFF_MIN_Y     = 216;
end

function tf = is_next_straight(b)
% rules.py _is_next_straight_pillar: a pillar on the NEXT straight, seen over
% the corner, touches the top of the pillar ROI at the far side of the frame.
c = K();
tf = false;
if ~isfield(b, 'c') || isempty(b.c), return; end
x = b.centroid(1);
far = (strcmp(b.color,'green') && x < c.EDGE_IGNORE_GREEN_MAX_X) || ...
      (strcmp(b.color,'red')   && x > c.EDGE_IGNORE_RED_MIN_X);
if ~far, return; end
pts = decode_contour(b.c);
tf = min(pts(:,2)) <= c.ROI_TOP + c.EDGE_IGNORE_TOP_PX;
end

function code = pick_target(world, allb)
% rules.py pick_target_block, reduced to the colour of the chosen pillar.
c = K();
code = 0;
cand = {};
for k = 1:numel(world)
    b = world{k};
    if strcmp(b.type, 'block') && any(strcmp(b.color, {'red','green'}))
        cand{end+1} = b; %#ok<AGROW>
    end
end
if isempty(cand), return; end
b0 = cand{1};
if numel(cand) > 1, b1 = cand{2}; else, b1 = []; end
x = b0.centroid(1); y = b0.centroid(2);
red_line_y = c.RED_HANDOFF_Y_EDGE + (c.RED_HANDOFF_Y_CENTER - c.RED_HANDOFF_Y_EDGE) * ...
    ((x - c.RED_HANDOFF_X_EDGE) / (c.RED_HANDOFF_X_CENTER - c.RED_HANDOFF_X_EDGE));

if strcmp(b0.color,'red') && x < c.RED_HANDOFF_X_CENTER && y >= red_line_y
    % stays on b0, or hands over to the next red: the colour is red either way
    code = 1;
    return;
end
if strcmp(b0.color,'green') && x > c.GREEN_HANDOFF_MIN_X && y >= c.GREEN_HANDOFF_MIN_Y
    % hands over to the next green (in view or hidden by the edge filter),
    % otherwise stays on b0: the colour is green in every case
    code = 2;
    return;
end
code = colour_code(b0.color);
end

function pts = decode_contour(s)
% Contours are stored as base64 int16 (x, y) pairs.
v = double(typecast(uint8(matlab.net.base64decode(s)), 'int16'));
pts = reshape(v, 2, []).';
end

function c = as_cell(x)
if isempty(x), c = {}; elseif iscell(x), c = x(:).'; else, c = num2cell(x(:).'); end
end

function code = colour_code(name)
switch name
    case 'red',     code = 1;
    case 'green',   code = 2;
    case 'magenta', code = 3;
    otherwise,      code = 0;
end
end

function d = parse_debug(list)
d = struct();
list = as_cell(list);
for k = 1:numel(list)
    s = list{k};
    j = strfind(s, ':');
    if isempty(j), continue; end
    key = s(1:j(1)-1);
    if isvarname(key), d.(key) = s(j(1)+1:end); end
end
end
