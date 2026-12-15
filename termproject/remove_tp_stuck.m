function remove_tp_stuck(m)
% REMOVE_TP_STUCK  이미 고쳐진 모델에서 걸림 탈출(Backup = mode 8)을 뺀다.
%
%   >> remove_tp_stuck                % termproject.slx 를 열어 고치고 저장한다
%   >> remove_tp_stuck('이름')        % 다른 모델
%
%   patch_tp_mission 이 예전에 넣은 것을 되돌린다 (지금의 patch_tp_mission 은 더 넣지 않는다)
%     1. MissionFSM — Backup 상태 · 전이 넷 · 입력 stuck · backup_done · bk_lo 와 그 From
%     2. ModeSwitch — psi_bk 입력 · k == 8 가지 · Fr_psi_bk
%     3. BerthRef   — 단계 되돌리기 조건의 "|| mode > 7.5"
%     4. BayPick    — pre 조건의 "|| k == 8"
%     5. MissionAux — stuck · backup_done · bk_lo · psi_bk · st 출력, sq · st_prev 입력,
%                     SQ(stuck_q) 상수 · StDly · Goto 넷
%     6. InitFcn    — stuck_q 검사
%   한 번만 돌리면 된다. 이미 빠져 있으면 아무것도 하지 않는다.

    if nargin < 1, m = 'termproject'; end
    here = fileparts(mfilename('fullpath'));
    cd(here);
    load_system(m);

    if isempty(find_system(m, 'LookUnderMasks','all', 'BlockType','Goto', 'GotoTag','stuck'))
        fprintf('  %s : 걸림 탈출이 이미 빠져 있음\n', m);
        return
    end

    S  = sfroot;
    mi = [m '/Mission'];

    % ---- 1) MissionFSM ---------------------------------------------------
    ch = S.find('-isa','Stateflow.Chart', '-regexp', 'Path', ['^' m '/Mission/MissionFSM$']);
    assert(numel(ch) == 1, 'MissionFSM 을 %d 개 찾았다', numel(ch));
    sK = ch.find('-isa','Stateflow.State', 'Name','Backup');
    assert(numel(sK) == 1, 'Backup 상태를 %d 개 찾았다', numel(sK));
    tr = ch.find('-isa','Stateflow.Transition');
    nt = 0;
    for k = 1:numel(tr)
        if isequal(tr(k).Source, sK) || isequal(tr(k).Destination, sK)
            delete(tr(k));  nt = nt + 1;
        end
    end
    assert(nt == 4, 'Backup 전이를 %d 개 찾았다 (4 개여야 한다)', nt);
    delete(sK);
    for nm = {'stuck','backup_done','bk_lo'}
        del_block([mi '/Fr_' nm{1}]);
        d = ch.find('-isa','Stateflow.Data', 'Name', nm{1});
        assert(numel(d) == 1, 'MissionFSM 입력 %s 를 찾지 못했다', nm{1});
        delete(d);
    end
    fprintf('  MissionFSM: Backup 상태 · 전이 넷 · 입력 셋 뺌\n');

    % ---- 2) ModeSwitch ---------------------------------------------------
    ms = S.find('-isa','Stateflow.EMChart', '-regexp', 'Path', ['^' m '/Mission/ModeSwitch$']);
    assert(numel(ms) == 1, 'ModeSwitch 를 찾지 못했다');
    del_block([mi '/Fr_psi_bk']);
    code = ms.Script;
    code = rep1(code, 'hold_kind, psi_aim, psi_bk)', 'hold_kind, psi_aim)');
    code = rep1(code, ['%    8 Backup    걸렸을 때의 선수각,  위치제어 (그 자리에서 0.5 m 뒤의 점으로 — 후진)' newline], '');
    code = rep1(code, ['elseif k == 8' newline '    psi_ref = psi_bk;     gate_p = 1;        gate_u = 0;' newline], '');
    ms.Script = code;
    fprintf('  ModeSwitch: psi_bk · mode 8 뺌\n');

    % ---- 3) BerthRef -----------------------------------------------------
    br = S.find('-isa','Stateflow.EMChart', '-regexp', 'Path', ['^' m '/.*BerthRef$']);
    assert(numel(br) == 1, 'BerthRef 를 찾지 못했다');
    br.Script = rep1(br.Script, ...
        'if mode < 2.5 || (mode > 3.5 && mode < 5.5) || mode > 7.5   % 1·2·4·5·8 에서는', ...
        'if mode < 2.5 || (mode > 3.5 && mode < 5.5)   % 1·2·4·5 에서는');
    fprintf('  BerthRef  : mode 8 조건 뺌\n');

    % ---- 4) BayPick ------------------------------------------------------
    bp = S.find('-isa','Stateflow.EMChart', '-regexp', 'Path', ['^' m '/BayPick/.*']);
    bp = bp(arrayfun(@(c) contains(c.Script, 'k == 8'), bp));
    assert(numel(bp) == 1, 'BayPick 에서 k == 8 을 쓰는 상자를 %d 개 찾았다', numel(bp));
    bp.Script = rep1(bp.Script, ...
        'pre = (k == 1 || k == 5 || k == 8);     % 8 Backup — 도킹 전에 걸려 물러나는 중일 수 있다', ...
        'pre = (k == 1 || k == 5);');
    fprintf('  BayPick   : mode 8 조건 뺌\n');

    % ---- 5) MissionAux ---------------------------------------------------
    s  = [m '/MissionAux'];
    fa = S.find('-isa','Stateflow.EMChart', '-regexp', 'Path', ['^' s '/MissionAux$']);
    assert(numel(fa) == 1, 'MissionAux 함수를 찾지 못했다');

    %  선을 모두 지우고 (입력 번호가 sq 뒤로 하나씩 당겨지므로) 아래에서 다시 긋는다
    L = find_system(s, 'FindAll','on', 'SearchDepth',1, 'Type','line');
    for k = 1:numel(L)
        if ishandle(L(k)), delete_line(L(k)); end
    end
    for nm = {'Go_stuck','Go_backup_done','Go_bk_lo','Go_psi_bk','SQ','StDly'}
        delete_block([s '/' nm{1}]);
    end

    code = fa.Script;
    code = rep1(code, 'psi_aim, stuck, backup_done, bk_lo, psi_bk, t_hold, t_berth, done, jh, t_in, t_al, st] = MissionAux(', ...
                      'psi_aim, t_hold, t_berth, done, jh, t_in, t_al] = MissionAux(');
    code = rep1(code, 'we, Ts, sq, t_prev,', 'we, Ts, t_prev,');
    code = rep1(code, 'ta_prev, st_prev)', 'ta_prev)');
    i0 = strfind(code, '%  걸림 탈출');
    assert(numel(i0) == 1 && endsWith(strtrim(code), 'psi_bk = st(4);'), ...
           'MissionAux 의 걸림 탈출 부분이 예상과 다르다');
    fa.Script = [strtrim(code(1:i0-1)) newline];

    ins  = {'x_n','y_n','u','v','mode','idx','x_ref_dock','y_ref_dock','dock_q_sel','bay_ready','psi'};
    cst  = {'HQ','DW','WN','WE','TS'};
    outs = {'at_hold','hold_done','hold_go','berth_done','undock_done','x_ref','y_ref','hold_kind','psi_aim'};
    dly  = {'THDly','TBDly','DoneDly','JhDly','TiDly','TaDly'};
    for k = 1:numel(outs)
        add_line(s, sprintf('MissionAux/%d', k), ['Go_' outs{k} '/1'], 'autorouting','on');
    end
    for k = 1:numel(ins)
        add_line(s, ['Fr_' ins{k} '/1'], sprintf('MissionAux/%d', k), 'autorouting','on');
    end
    for k = 1:numel(cst)
        add_line(s, [cst{k} '/1'], sprintf('MissionAux/%d', numel(ins) + k), 'autorouting','on');
    end
    nIn = numel(ins) + numel(cst);
    no  = numel(outs);
    for k = 1:numel(dly)
        add_line(s, [dly{k} '/1'], sprintf('MissionAux/%d', nIn + k), 'autorouting','on');
        add_line(s, sprintf('MissionAux/%d', no + k), [dly{k} '/1'], 'autorouting','on');
    end
    add_line(s, sprintf('MissionAux/%d', no+1), 'Log_tp_hold_t/1',  'autorouting','on');
    add_line(s, sprintf('MissionAux/%d', no+2), 'Log_tp_berth_t/1', 'autorouting','on');
    fprintf('  MissionAux: 걸림 판단 · 출력 넷 · SQ · StDly 뺌\n');

    % ---- 6) InitFcn ------------------------------------------------------
    init = get_param(m, 'InitFcn');
    if contains(init, 'stuck_q')
        set_param(m, 'InitFcn', rep1(init, ' && exist(''stuck_q'',''var'')', ''));
        fprintf('  InitFcn   : stuck_q 검사 뺌\n');
    end

    left = find_system(m, 'LookUnderMasks','all', 'RegExp','on', 'GotoTag','^(stuck|backup_done|bk_lo|psi_bk)$');
    assert(isempty(left), '걸림 탈출 Goto/From 이 %d 개 남았다', numel(left));

    save_system(m);
    fprintf('  %s.slx 저장\n', m);
end

function del_block(b)
    ph = get_param(b, 'PortHandles');
    for p = [ph.Inport ph.Outport]
        l = get_param(p, 'Line');
        if l ~= -1, delete_line(l); end
    end
    delete_block(b);
end

function s = rep1(s, old, new)
    n = numel(strfind(s, old));
    assert(n == 1, '"%s" 를 %d 번 찾았다 (1 번이어야 한다)', old, n);
    s = strrep(s, old, new);
end
