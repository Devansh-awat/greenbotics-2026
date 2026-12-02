function L = real_layouts()
% real_layouts  The field-test layouts our real robot actually drove, with
%   the real outcome recorded on the run sheets, so the simulator can be run
%   on exactly the same pillar placements.
%
%   Source of every layout and every real outcome:
%     test/field_logs/coverage_matrix.md  (typed copy of the scanned sheets)
%     test/input_config/pillar_configs_input.txt  (M1-M7)
%
%   Real outcome codes (first attempt in each direction):
%     'clean'   - finished 3 laps + parking, no contact noted
%     'contact' - finished, but a wall / parking-marker contact was noted
%     'fail'    - did not finish cleanly (crossed out on the sheet)
%
%   ACW = anti-clockwise on the seat diagram (robot leaves the start
%   section past seat 5 towards seats 6/7). CW is the reverse.
%   Phase 2 (C1-C24, C8a): 21-22 Aug first testing round, R1 = ACW, R2 = CW.
%   Phase 3 (M1-M7): 23-24 Aug, all re-confirmed clean in both directions.

L = struct('id',{},'phase',{},'pillars',{},'real_acw',{},'real_cw',{},'real_note',{});

add('C1',  '5G 6R 11R 13R 17R 18G 1G 3R', 'fail',    'clean',   'ACW: hit left parking marker');
add('C2',  '5G 6G 10G 12G 16R 18G 2R 3R', 'contact', 'clean',   'ACW: hit inner wall in all three laps');
add('C3',  '5G 7R 11R 12G 16G 18R',       'clean',   'fail',    'CW: hit left parking marker while reversing');
add('C4',  '5G 7G 11R 13G 17R 20G 3R',    'clean',   'clean',   '');
add('C5',  '5R 6R 10G 13R 16G 19R 2G 3R', 'clean',   'clean',   '');
add('C6',  '5R 6G 11R 12G 17R 18G 1R 3G', 'fail',    'clean',   'ACW: hit right parking marker in two laps');
add('C7',  '5R 7R 15R 20G',               'contact', 'clean',   'ACW: partial impact');
add('C8',  '5R 7G 10G 13G 17R 18R 2G 3R', 'contact', 'fail',    'ACW: hit left parking marker while parking; CW: hit green pillar at seat 13');
add('C8a', '5R 7R 10G 14G 19R 2R 3G',     'clean',   'clean',   '');
add('C9',  '4R 2R 18R 16R 12R 10R 6G',    'fail',    'clean',   'ACW: hit green pillar at seat 16, then inner wall');
add('C10', '4R 2G 18G 16G 12R 10G 7R',    'clean',   'fail',    'CW: parking-marker contacts, knocked it down');
add('C11', '4R 2R 19G 17R 12G 11R 6G',    'contact', 'clean',   'ACW: left parking marker hit');
add('C12', '4R 1G 19G 16R 7G',            'clean',   'clean',   '');
add('C13', '4G 2R 12R 6R',                'clean',   'clean',   '');
add('C14', '4G 2G 16R 7G',                'clean',   'clean',   '');
add('C15', '4G 1R 11R 13R 7G',            'clean',   'clean',   '');
add('C16', '4G 1G 10G 13R 20G 18G',       'clean',   'clean',   '');
add('C17', '3R 2R 18R 16R 13G 10R 5R',    'clean',   'clean',   '');
add('C18', '3R 1R 18R 16G 12G 10R 6G 5R', 'clean',   'clean',   '');
add('C19', '3R 2G 19G 15R 10R 6R 5G',     'clean',   'clean',   '');
add('C20', '3R 1G 19G 17G 12R 10R 6G 5G', 'clean',   'clean',   '');
add('C21', '3G 2R 18R 17G 7G 5R',         'clean',   'clean',   '');
add('C22', '3G 1R 18R 14G 10R 7G 5R',     'clean',   'clean',   '');
add('C23', '3G 2G 18R 15G 9R 5G',         'clean',   'clean',   '');
add('C24', '3G 1G 18R 16R 12R 10G 6G 5G', 'clean',   'clean',   '');

add('M1', '5G 7R 10R 15G 19R 1G 3R',      'clean',   'clean',   'Phase 3');
add('M2', '5G 7R 10G 15R 18R 1G 3R',      'clean',   'clean',   'Phase 3');
add('M3', '5R 7R 10G 15G 18R 2G 3G',      'clean',   'clean',   'Phase 3');
add('M4', '4G 2R 18R 16R 12G 10G 6R',     'clean',   'clean',   'Phase 3');
add('M5', '5G 6G 10G 12G 16R 18G 2R 3R',  'clean',   'clean',   'Phase 3');
add('M6', '5R 6G 11R 12G 17R 18G 2R 3G',  'clean',   'clean',   'Phase 3');
add('M7', '4R 2R 19G 17R 12G 11R 6G',     'clean',   'clean',   'Phase 3');

    function add(id, pillars, acw, cw, note)
        k = numel(L) + 1;
        L(k).id        = id;
        L(k).phase     = ternary_phase(id);
        L(k).pillars   = pillars;
        L(k).real_acw  = acw;
        L(k).real_cw   = cw;
        L(k).real_note = note;
    end
end

function p = ternary_phase(id)
if id(1) == 'M', p = 3; else, p = 2; end
end
