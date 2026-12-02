function R = compare_real_layouts(ids, nav_mode, out_file, cam_noise)
% compare_real_layouts  Sim-vs-real check: run the simulator on the exact
%   pillar layouts our robot drove on the field (real_layouts.m) and line
%   the simulated result up with the real outcome from the run sheets.
%
%   R = compare_real_layouts()                 → all 32 layouts, 'gyro' mode
%   R = compare_real_layouts({'C1','M5'})      → a subset
%   R = compare_real_layouts([], 'field')      → baseline navigation mode
%   R = compare_real_layouts([], 'gyro', 'results/sim_vs_real_gyro.csv')
%   R = compare_real_layouts([], 'gyro', '', struct('gain',0.25,'cast',8,'sigma',12,'blur',3))
%       → same, with a degraded camera (camera_noise.m); noise is seeded
%         per run (rng(k)), so results are repeatable
%
%   Direction mapping. Our seat diagram (test/input_config/
%   diagnostic_pillar_numbering.png) and the simulator both use image
%   coordinates (x right, y down) and the same mat dimensions, so seats map
%   straight onto mat coordinates. "ACW" on our run sheets means the robot
%   leaves the start section past seat 5 towards seats 6/7, i.e. heading
%   east along the bottom section. In the simulator that start pose is the
%   'cw' setting of set_direction.m (start in the left half, heading east).
%   The labels differ only because the simulator names directions in a
%   y-up sense; the geometry is the same. Real "CW" maps to sim 'ccw'.
%
%   No real-robot data is generated here. Real outcomes are copied from the
%   run sheets (see real_layouts.m); everything else is simulated.

if nargin < 1, ids = []; end
if nargin < 2 || isempty(nav_mode), nav_mode = 'gyro'; end
if nargin < 3, out_file = ''; end
if nargin < 4, cam_noise = []; end

here = fileparts(mfilename('fullpath'));
addpath(here);
[P0, CFG] = sim_setup();
P0.verbose  = false;
P0.nav_mode = nav_mode;
if ~isempty(cam_noise), CFG.cam_noise = cam_noise; end

L = real_layouts();
if ~isempty(ids)
    keep = ismember({L.id}, ids);
    L = L(keep);
end

R = struct('id',{},'pillars',{},'real_dir',{},'sim_dir',{},'real',{}, ...
           'sim',{},'laps',{},'park',{},'touches',{},'reverses',{}, ...
           'min_pillar',{},'min_wall',{},'time',{},'note',{});

fprintf('Sim vs real on %d field layouts, %s mode, camera noise %s\n', ...
        numel(L), nav_mode, ternary_str(isempty(cam_noise),'off','on'));
for i = 1:numel(L)
    obs = layout_to_obstacles(L(i).pillars, P0);
    dirs = {'ACW','cw', L(i).real_acw; 'CW','ccw', L(i).real_cw};
    for d = 1:2
        P   = set_direction(P0, dirs{d,2});
        rng(1000*i + d);   % repeatable noise per layout and direction
        log = simulate_run(obs, P, CFG);
        k = numel(R) + 1;
        R(k).id         = L(i).id;
        R(k).pillars    = L(i).pillars;
        R(k).real_dir   = dirs{d,1};
        R(k).sim_dir    = dirs{d,2};
        R(k).real       = dirs{d,3};
        R(k).sim        = classify(log);
        R(k).laps       = log.laps_done;
        R(k).park       = log.park_result;
        R(k).touches    = log.barrier_touches;
        R(k).reverses   = log.n_reverses;
        R(k).min_pillar = log.min_block_clear;
        R(k).min_wall   = log.min_wall_clear;
        R(k).time       = log.total_time;
        R(k).note       = L(i).real_note;
        fprintf('  %-4s %-3s real=%-7s sim=%-7s laps %d park=%-7s touch=%d revs=%d pillar=%.3f wall=%.3f t=%.1f\n', ...
            R(k).id, R(k).real_dir, R(k).real, R(k).sim, R(k).laps, ...
            R(k).park, R(k).touches, R(k).reverses, R(k).min_pillar, ...
            R(k).min_wall, R(k).time);
    end
end

if ~isempty(out_file)
    write_csv(R, out_file);
    fprintf('Saved %s\n', out_file);
end
end

% ──────────────────────────────────────────────────────────────────────────
function c = classify(log)
% Same classes as the run sheets.
%   fail    - mission not complete (3 laps + parked)
%   contact - completed, but a parking barrier was touched
%   clean   - completed without either
% Pillar "grazes" (robot centre reaching the 0.14 m collision circle) are
% reported separately in min_pillar: the circle is drawn around the robot's
% half-diagonal, so it is conservative and does not by itself mean the real
% car's body would touch the pillar.
if ~(log.mission_complete && log.laps_done >= 3)
    c = 'fail';
elseif log.barrier_touches > 0
    c = 'contact';
else
    c = 'clean';
end
end

function obs = layout_to_obstacles(str, P)
% Seat numbers (1-21) as on our printed field, in metres from the mat centre
% (x right, y down). Inner row 0.90 m, outer row 1.10 m from the centre
% (600 / 400 mm from the outer wall), slots at -0.5 / 0 / +0.5 m.
S = seat_table();
tok = regexp(strtrim(str), '\s+', 'split');
obs = struct('color',{},'x',{},'y',{});
for t = 1:numel(tok)
    s = tok{t};
    n = str2double(s(1:end-1));
    col = upper(s(end));
    k = numel(obs) + 1;
    if col == 'R', obs(k).color = 'red'; else, obs(k).color = 'green'; end
    obs(k).x = P.cx + S(n,1)/P.scale;
    obs(k).y = P.cy + S(n,2)/P.scale;
end
end

function S = seat_table()
S = nan(21,2);
% Right side: inner 6/8/10, outer 7/9/11, bottom to top
S(6,:)  = [ 0.90  0.5]; S(7,:)  = [ 1.10  0.5];
S(8,:)  = [ 0.90  0.0]; S(9,:)  = [ 1.10  0.0];
S(10,:) = [ 0.90 -0.5]; S(11,:) = [ 1.10 -0.5];
% Top: inner 12/14/16, outer 13/15/17, right to left
S(12,:) = [ 0.5 -0.90]; S(13,:) = [ 0.5 -1.10];
S(14,:) = [ 0.0 -0.90]; S(15,:) = [ 0.0 -1.10];
S(16,:) = [-0.5 -0.90]; S(17,:) = [-0.5 -1.10];
% Left: inner 18/20/2, outer 19/21/1, top to bottom
S(18,:) = [-0.90 -0.5]; S(19,:) = [-1.10 -0.5];
S(20,:) = [-0.90  0.0]; S(21,:) = [-1.10  0.0];
S(2,:)  = [-0.90  0.5]; S(1,:)  = [-1.10  0.5];
% Bottom (parking side, inner row only): 3/4/5 left to right
S(3,:)  = [-0.5  0.90]; S(4,:)  = [ 0.0  0.90]; S(5,:)  = [ 0.5  0.90];
end

function write_csv(R, f)
fid = fopen(f, 'w');
fprintf(fid, 'id,pillars,real_dir,sim_dir,real,sim,laps,park,barrier_touches,reverses,min_pillar_m,min_wall_m,sim_time_s,real_note\n');
for k = 1:numel(R)
    fprintf(fid, '%s,"%s",%s,%s,%s,%s,%d,%s,%d,%d,%.3f,%.3f,%.1f,"%s"\n', ...
        R(k).id, R(k).pillars, R(k).real_dir, R(k).sim_dir, R(k).real, ...
        R(k).sim, R(k).laps, R(k).park, R(k).touches, R(k).reverses, ...
        R(k).min_pillar, R(k).min_wall, R(k).time, R(k).note);
end
fclose(fid);
end

function s = ternary_str(c, a, b)
if c, s = a; else, s = b; end
end
