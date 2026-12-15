function patch_tp_mission(m)
% PATCH_TP_MISSION  임무 순서를 텀프로젝트에 맞게 고친다 — 위치유지 -> 도킹 -> 이탈 -> 나머지 구간.
%
%   >> patch_tp_mission('termproject')       % 파일을 열어 고치고 저장한다
%   build_tp_avoid 는 termproject_oa 를 만들 때 이것을 스스로 부른다 (저장은 build 가 한다)
%   설정은 termproject_setup 의 hold_q (13절) · dock_q · dock_dwell (6절) 이다.
%
%   상태 (mode)
%     1 WpFollow   LOS
%     2 Loiter     벡터필드
%     3 Dock       BerthRef 3단계 — 접근점 -> 선수각 맞추고 정지 -> **순수 옆걸음**
%     4 Finish     마지막 웨이포인트에서 위치 유지                       (뜻이 바뀜)
%     5 Hold       hold_wp 에서 정지 유지                                 (새로)
%     6 Undock     선수각을 그대로 두고 접근점까지 옆걸음으로 나온다      (새로)
%     7 Berthed    선석에서 정지 유지 — dock_dwell 초                     (새로)
%
%   전이
%     WpFollow -> Loiter   [at_loiter > 0.5]       (그대로)
%     Loiter   -> WpFollow [turns >= req_turns]    (그대로)
%     WpFollow -> Hold     [at_hold > 0.5]         새로
%     Hold     -> WpFollow [hold_go > 0.5]         새로 (도킹으로 이어지지 않는 위치유지)
%     Hold     -> Dock     [hold_done > 0.5]       새로
%     Dock     -> Berthed  [phase > 2.5]           Dock -> Finish 를 돌려 붙임
%     Berthed  -> Undock   [berth_done > 0.5]      새로
%     Undock   -> WpFollow [undock_done > 0.5]     새로
%     WpFollow -> Finish   [at_end > 0.5]          WpFollow -> Dock 을 돌려 붙임
%
%   고치는 곳
%     1. Stateflow — 위 상태 셋 · 전이 다섯, 입력 넷 (Mission 안에서 From 으로 받는다)
%     2. ModeSwitch — 상태 일곱을 지령으로 (스크립트 통째로 바꾼다)
%     3. BerthRef — 1·2·4·5 에서는 접안 단계를 0 으로 되돌린다
%        (원래는 mode >= 3 이면 단계를 올렸다 — Hold(5) 동안 단계가 올라가 버리면 Dock 에서
%         접근점을 건너뛴다)
%     4. BerthRef 의 x_ref · y_ref 태그를 x_ref_dock · y_ref_dock 으로, MissionAux 가 고른 것을 x_ref · y_ref 로
%     5. MissionAux 상자 — at_hold · hold_done · berth_done · undock_done 과 기준점
%     6. BayPick 상자 — 카메라(bay_picker.py)가 고른 베이를 /dock/bay 로 받아 한 번 잡고,
%        BerthRef 의 dock_q 상수를 그 베이로 바꾼 dock_q_sel 로 갈아 끼운다.
%        위치유지(5) 중 선수각은 도크 구조물 가운데(psi_look)를 본다 — 표식 셋이 화면에 들게.
%        베이를 못 잡으면 위치유지가 bay_wait 초 지난 뒤 기본 베이(dock_east)로 간다
%
%   제어기는 고치지 않는다. 위치 유지·순수 옆걸음은 6주차 동적위치제어(OuterLoop · InnerLoop
%   · 선수추진기) 그대로다. 옆걸음 중 선수각은 dpsi 에 묶이고, 전후 오차가 0 이라 u 지령도 0 이다.

    standalone = ~bdIsLoaded(m);
    if standalone, load_system(m); end

    if ~isempty(find_tag(m, 'Goto', 'undock_done'))
        fprintf('  Mission   : 이미 고쳐져 있음\n');
        if standalone, close_system(m, 0); end
        return
    end
    assert(isempty(find_tag(m, 'Goto', 'at_hold')), ...
           '옛 patch_tp_hold 가 적용된 모델이다 — build_tp_avoid 로 termproject.slx 에서 새로 만들 것');

    S = sfroot;

    % ---- 1) Stateflow ----------------------------------------------------
    ch = S.find('-isa','Stateflow.Chart', '-regexp', 'Path', ['^' m '/Mission/MissionFSM$']);
    assert(numel(ch) == 1, 'MissionFSM 을 %d 개 찾았다', numel(ch));
    sW = one(ch, 'State', 'WpFollow');
    sL = one(ch, 'State', 'Loiter');
    sD = one(ch, 'State', 'Dock');
    sF = one(ch, 'State', 'Finish');

    newIn = {'at_hold','hold_done','hold_go','berth_done','undock_done'};
    for k = 1:numel(newIn)
        d = Stateflow.Data(ch);  d.Name = newIn{k};  d.Scope = 'Input';
    end

    sH = add_state(ch, 'Hold',    5, [430 310 210 70]);
    sU = add_state(ch, 'Undock',  6, [790 310 210 70]);
    sB = add_state(ch, 'Berthed', 7, [790 530 210 70]);

    %  돌려 붙이기 — 원래 WpFollow -> Dock [at_end] 은 Finish 로, Dock -> Finish [phase] 는 Berthed 로
    tEnd = one_tr(ch, '[at_end > 0.5]');
    tEnd.Destination = sF;
    tPh  = one_tr(ch, '[phase > 2.5]');
    tPh.Destination  = sB;

    add_tr(ch, sW, sH, '[at_hold > 0.5]');
    add_tr(ch, sH, sD, '[hold_done > 0.5]');
    add_tr(ch, sH, sW, '[hold_go > 0.5]');           % 도킹으로 이어지지 않는 위치유지 (WP6)
    add_tr(ch, sB, sU, '[berth_done > 0.5]');
    add_tr(ch, sU, sW, '[undock_done > 0.5]');

    mi  = [m '/Mission'];
    pos = get_param([mi '/MissionFSM'], 'Position');
    for k = 1:numel(newIn)
        p = ch.find('-isa','Stateflow.Data','Name',newIn{k}).Port;
        add_block('simulink/Signal Routing/From', [mi '/Fr_' newIn{k}], 'GotoTag', newIn{k}, ...
                  'Position', [pos(1)-180 pos(4)+20+40*(k-1) pos(1)-90 pos(4)+40+40*(k-1)]);
        add_line(mi, ['Fr_' newIn{k} '/1'], sprintf('MissionFSM/%d', p), 'autorouting','on');
    end
    fprintf('  Stateflow : Hold(5) · Undock(6) · Berthed(7) 와 전이를 더함\n');

    % ---- 2) ModeSwitch ---------------------------------------------------
    ms = S.find('-isa','Stateflow.EMChart', '-regexp', 'Path', ['^' m '/Mission/ModeSwitch$']);
    assert(numel(ms) == 1, 'ModeSwitch 를 찾지 못했다');
    sig = 'function [psi_ref, gate_p, gate_u] = ModeSwitch(mode, psi_los, psi_lo, psi_dock, gate_d)';
    assert(startsWith(strtrim(ms.Script), sig), 'ModeSwitch 의 입출력이 예상과 다르다');
    ms.Script = strjoin({
'function [psi_ref, gate_p, gate_u] = ModeSwitch(mode, psi_los, psi_lo, psi_dock, gate_d, psi_look, hold_kind, psi_aim)'
'%#codegen'
'%  상태 번호를 받아 **쓸 지령**을 고른다 (patch_tp_mission). 판단은 상태기계가 이미 끝냈다.'
'%'
'%    1 WpFollow  LOS 선수각,          전진 속도 u_ref'
'%    2 Loiter    벡터필드 선수각,     전진 속도 u_ref'
'%    3 Dock      부두 선수각,         위치제어 (BerthRef 기준점 — 접근점 · 옆걸음)'
'%    4 Finish    LOS 선수각,          위치제어 (마지막 웨이포인트를 지킨다)'
'%    5 Hold      위치제어로 정지. 도킹 앞(hold_kind 1)이면 도크를 보고(카메라가 표식을 고름),'
'%                아니면 겨냥점(psi_aim — WP6 은 진입 게이트 빨강·초록 공의 가운데)을 본다'
'%    6 Undock    부두 선수각,         위치제어 (접근점까지 옆걸음으로 나온다)'
'%    7 Berthed   부두 선수각,         위치제어 (선석에서 정지)'
'%  기준점은 MissionAux 가 x_ref · y_ref 로 고른다'
'k = round(mode);'
'if k == 2'
'    psi_ref = psi_lo;     gate_p = 0;        gate_u = 1;'
'elseif k == 3'
'    psi_ref = psi_dock;   gate_p = gate_d;   gate_u = 0;'
'elseif k == 6 || k == 7'
'    psi_ref = psi_dock;   gate_p = 1;        gate_u = 0;'
'elseif k == 5 && hold_kind > 0.5'
'    psi_ref = psi_look;   gate_p = 1;        gate_u = 0;'
'elseif k == 5'
'    psi_ref = psi_aim;    gate_p = 1;        gate_u = 0;'
'elseif k == 4'
'    psi_ref = psi_los;    gate_p = 1;        gate_u = 0;'
'else'
'    psi_ref = psi_los;    gate_p = 0;        gate_u = 1;'
'end'
        }, newline);
    pl = ms.find('-isa','Stateflow.Data','Name','psi_look').Port;
    pms = get_param([mi '/ModeSwitch'], 'Position');
    add_block('simulink/Signal Routing/From', [mi '/Fr_psi_look'], 'GotoTag','psi_look', ...
              'Position', [pms(1)-140 pms(4)+30 pms(1)-50 pms(4)+50]);
    add_line(mi, 'Fr_psi_look/1', sprintf('ModeSwitch/%d', pl), 'autorouting','on');
    pk = ms.find('-isa','Stateflow.Data','Name','hold_kind').Port;
    add_block('simulink/Signal Routing/From', [mi '/Fr_hold_kind'], 'GotoTag','hold_kind', ...
              'Position', [pms(1)-140 pms(4)+70 pms(1)-50 pms(4)+90]);
    add_line(mi, 'Fr_hold_kind/1', sprintf('ModeSwitch/%d', pk), 'autorouting','on');
    pa = ms.find('-isa','Stateflow.Data','Name','psi_aim').Port;
    add_block('simulink/Signal Routing/From', [mi '/Fr_psi_aim'], 'GotoTag','psi_aim', ...
              'Position', [pms(1)-140 pms(4)+110 pms(1)-50 pms(4)+130]);
    add_line(mi, 'Fr_psi_aim/1', sprintf('ModeSwitch/%d', pa), 'autorouting','on');
    fprintf('  ModeSwitch: 상태 일곱을 지령으로 (위치유지는 psi_look)\n');

    % ---- 3) BerthRef — 단계 되돌리기 ------------------------------------
    br = S.find('-isa','Stateflow.EMChart', '-regexp', 'Path', ['^' m '/.*BerthRef$']);
    assert(numel(br) == 1, 'BerthRef 를 찾지 못했다');
    code = br.Script;
    old = ['if mode < 2.5' newline];
    assert(count(code, old) == 1, 'BerthRef 에서 "if mode < 2.5" 줄을 찾지 못했다');
    code = strrep(code, old, ['if mode < 2.5 || (mode > 3.5 && mode < 5.5)   ' ...
        '% 1·2·4·5 에서는 단계를 0 으로 (patch_tp_mission). 3·6·7 에서만 단계를 쥔다' newline]);
    %  옆걸음 시작 조건을 조인다 — 5° · 0.20 m/s 로 들어가면 옆걸음 중 자세오차가 4.7° 까지
    %  (판정 5°), 접근점에서 1 m 어긋난 채 들어가면 그 오차를 지우는 전진 속력이 0.23 m/s
    %  (판정 0.25) 까지 나왔다 (파이썬 모의시험, 베이 셋). 2° · 0.10 m/s · 접근점 0.5 m 안
    %  으로 조이면 최대 1.9° · 0.10 m/s
    oldE = '    if abs(e) < 5*pi/180 && abs(u) < 0.20, ph = 2; end';
    assert(count(code, oldE) == 1, 'BerthRef 에서 옆걸음 시작 조건 줄을 찾지 못했다');
    br.Script = strrep(code, oldE, ...
        '    if abs(e) < 2*pi/180 && abs(u) < 0.10 && sqrt((ax - x_n)^2 + (ay - y_n)^2) < 0.5, ph = 2; end');
    fprintf('  BerthRef  : 도킹·선석·이탈(3·6·7) 에서만 단계를 쥠, 옆걸음 시작 2° · 0.1 m/s · 0.5 m\n');

    % ---- 4) 접안 기준점 태그 이름 바꾸기 ---------------------------------
    for tg = {'x_ref','y_ref'}
        g = find_tag(m, 'Goto', tg{1});
        assert(numel(g) == 1, '%s Goto 가 %d 개다 (1 개여야 한다)', tg{1}, numel(g));
        set_param(g{1}, 'GotoTag', [tg{1} '_dock']);
        set_param(g{1}, 'Name',    ['Go_' tg{1} '_dock']);
    end

    % ---- 4.5) BerthRef 의 dock_q 상수를 dock_q_sel 로 -----------------------
    dqc = find_system(m, 'LookUnderMasks','all', 'BlockType','Constant', 'Value','dock_q');
    assert(numel(dqc) == 1, 'dock_q 상수 블록을 %d 개 찾았다 (1 개여야 한다)', numel(dqc));
    par = get_param(dqc{1}, 'Parent');
    ph  = get_param(dqc{1}, 'PortHandles');
    lh  = get_param(ph.Outport, 'Line');
    dst = get_param(lh, 'DstPortHandle');
    pq  = get_param(dqc{1}, 'Position');
    delete_line(lh);
    delete_block(dqc{1});
    fq = add_block('simulink/Signal Routing/From', [par '/Fr_dock_q_sel'], 'GotoTag','dock_q_sel', ...
                   'Position', [pq(1)-30 pq(2) pq(3)+30 pq(4)]);
    fph = get_param(fq, 'PortHandles');
    for k = 1:numel(dst)
        add_line(par, fph.Outport, dst(k), 'autorouting','on');
    end
    fprintf('  BerthRef  : dock_q 상수 -> dock_q_sel (카메라가 고른 베이)\n');

    % ---- 4.6) BayPick ----------------------------------------------------
    addBayPick(m);

    % ---- 5) MissionAux ---------------------------------------------------
    b  = find_system(m, 'SearchDepth', 1, 'Type', 'block');
    P  = cell2mat(get_param(b, 'Position'));
    x0 = min(P(:,1));  y0 = max(P(:,4)) + 120;
    s  = [m '/MissionAux'];
    add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', [x0+260 y0 x0+460 y0+100]);
    Simulink.SubSystem.deleteContents(s);
    set_param(s, 'BackgroundColor', '[0.88,0.80,0.95]');      % 보라 = 미션 판단

    ins = {'x_n','y_n','u','v','mode','idx','x_ref_dock','y_ref_dock','dock_q_sel','bay_ready','psi'};
    for k = 1:numel(ins)
        add_block('simulink/Signal Routing/From', [s '/Fr_' ins{k}], 'GotoTag', ins{k}, ...
                  'Position', [40 30+50*(k-1) 130 50+50*(k-1)]);
    end
    cst = {'HQ','hold_q'; 'DW','dock_dwell'; 'WN','wp_north'; 'WE','wp_east'; 'TS','Ts_ctrl'};
    for k = 1:size(cst,1)
        add_block('simulink/Sources/Constant', [s '/' cst{k,1}], 'Value', cst{k,2}, ...
                  'Position', [40 430+50*(k-1) 130 450+50*(k-1)]);
    end

    add_block('simulink/User-Defined Functions/MATLAB Function', [s '/MissionAux'], ...
              'Position', [260 30 480 820]);
    setFcn(s, 'MissionAux', strjoin({
'function [at_hold, hold_done, hold_go, berth_done, undock_done, x_ref, y_ref, hold_kind, psi_aim, t_hold, t_berth, done, jh, t_in, t_al] = MissionAux( ...'
'         x_n, y_n, u, v, mode, idx, xd, yd, dq, bay_ready, psi, hq, dwell, wn, we, Ts, t_prev, tb_prev, done_prev, jh_prev, ti_prev, ta_prev)'
'%#codegen'
'% 상태기계에 넣을 사건과, 위치제어가 따라갈 기준점을 낸다 (patch_tp_mission).'
'%   hq = hold_q  — 위치유지 지점마다 한 열 (termproject_setup 13절)'
'%        [hx; hy; T; Rh; Vh; Rin; hwp; to_dock; aim_n; aim_e; aim_tol]'
'%        aim_n · aim_e  도킹으로 이어지지 않는 지점에서 멈춘 채 겨눌 점 (WP6 = 진입 게이트 가운데)'
'%        aim_tol        재정렬 — 선수각이 겨냥 방향에서 이 안이면 맞은 것 [rad]'
'%        aim_wait       Hold 에 들어온 뒤 이 시간 [s] 이 지나면 무조건 출발 (멈춰 서 버리지 않게)'
'%        aim_settle     재정렬 — 이 시간 [s] 연속 맞아야 출발'
'%   도킹으로 이어지지 않는 지점의 순서 : ① 정지·대기 (반경·속력만 본다, hold_time 초)'
'%                                       ② 재정렬 — 겨냥점을 다시 계산해 선수를 맞추고 aim_settle 초 버팀'
'%                                       ③ 출발'
'%        to_dock = 1 이면 끝나고 도킹(3)으로 — 베이 결정(bay_ready)까지 기다리고 도크를 본다'
'%        to_dock = 0 이면 끝나고 WpFollow(1)로 — 멈춘 채 다음 구간 침로로 돌려 두고 떠난다'
'%   dq = dock_q_sel = [dx; dy; dpsi; La; sd; Rd; Rs]  BayPick 이 고른 베이,  dwell 선석 정지 시간 [s]'
'%   done 은 지점별 걸쇠를 비트로 모은 수 (지점 j 가 끝나면 2^(j-1) 을 더한다) — 지점마다 한 번만'
'%   jh   는 지금 머무는 위치유지 지점 번호. WpFollow 에서 정하고 Hold 동안 붙들고 있다'
'dx = dq(1);  dy = dq(2);  dpsi = dq(3);  La = dq(4);  sd = dq(5);  Rs = dq(7);'
''
'%  접근점 — BerthRef 의 식과 글자까지 같다'
'ax = dx - sd*La*sin(dpsi);'
'ay = dy + sd*La*cos(dpsi);'
''
'k    = round(mode);'
'kk   = round(idx);'
'spd  = sqrt(u*u + v*v);'
'done = done_prev;'
'nh   = size(hq, 2);'
''
'%  다음에 들를 위치유지 지점 — 이 구간 끝이거나(hwp-1) 이미 그 점으로 넘어갔고(hwp), 아직 안 한 것'
'jc = 0;'
'for j = 1:nh'
'    if jc == 0 && (kk == hq(7,j) - 1 || kk == hq(7,j)) && mod(floor(done / 2^(j-1)), 2) < 0.5'
'        jc = j;'
'    end'
'end'
'if k == 5'
'    jh = jh_prev;                     % Hold 동안은 들어올 때 정한 지점'
'else'
'    jh = jc;'
'end'
''
'at_hold = 0;  hold_done = 0;  hold_go = 0;  hold_kind = 0;  psi_aim = psi;'
'if k == 1 && jc > 0'
'    d = sqrt((x_n - hq(1,jc))^2 + (y_n - hq(2,jc))^2);'
'    at_hold = double(d <= hq(6,jc));'
'end'
''
't_hold = 0;  t_berth = 0;  t_in = 0;  t_al = 0;'
'x_ref = xd;  y_ref = yd;              % 3 Dock · 7 Berthed : BerthRef 의 기준점 그대로'
'if k == 5 && jh > 0'
'    hx = hq(1,jh);  hy = hq(2,jh);'
'    x_ref = hx;  y_ref = hy;          % Hold — 웨이포인트에 묶는다'
'    d = sqrt((x_n - hx)^2 + (y_n - hy)^2);'
'    hold_kind = hq(8,jh);'
'    aligned = true;'
'    if hq(8,jh) < 0.5'
'        %  겨냥 — 매 순간 지금 자리에서 겨냥점으로 다시 계산한다. 대기 중 밀려났어도 재정렬은'
'        %  그 자리에서 본 게이트 가운데로 한다. ModeSwitch 가 Hold 내내 이 값을 선수각 지령으로 쓴다'
'        psi_aim = atan2(hq(10,jh) - y_n, hq(9,jh) - x_n);'
'        e_aim   = atan2(sin(psi_aim - psi), cos(psi_aim - psi));'
'        aligned = abs(e_aim) <= hq(11,jh);'
'    end'
'    t_in = ti_prev + Ts;'
'    %  ① 정지·대기 — 반경 안 AND 느림이 **연속** hold_time 초. 하나라도 깨지면 0 부터'
'    if d <= hq(4,jh) && spd <= hq(5,jh), t_hold = t_prev + Ts; end'
'    late = hq(8,jh) < 0.5 && t_in >= hq(12,jh);'
'    if (t_hold >= hq(3,jh) || late) && mod(floor(done / 2^(jh-1)), 2) < 0.5'
'        done = done + 2^(jh-1);'
'    end'
'    fin = mod(floor(done / 2^(jh-1)), 2) > 0.5;'
'    if hq(8,jh) > 0.5'
'        hold_done = double(fin && bay_ready > 0.5);'
'    else'
'        %  ② 재정렬 — 대기를 마친 뒤 선수가 겨냥점(위에서 지금 자리로 다시 계산)에 aim_settle 초 연속 맞으면'
'        if fin && aligned, t_al = ta_prev + Ts; end'
'        %  ③ 출발 (aim_wait 가 지나면 정렬이 안 돼도 출발)'
'        hold_go = double(fin && (t_al >= hq(13,jh) || late));'
'    end'
'elseif k == 4'
'    n = numel(wn);'
'    x_ref = wn(n);  y_ref = we(n);    % Finish — 마지막 웨이포인트를 지킨다'
'elseif k == 6'
'    x_ref = ax;  y_ref = ay;          % Undock — 접근점까지 옆걸음 (선수각은 dpsi 그대로)'
'elseif k == 7'
'    db = sqrt((x_n - dx)^2 + (y_n - dy)^2);'
'    if db <= Rs && spd <= hq(5,1), t_berth = tb_prev + Ts; end  % 선석(접안 완료 반경 Rs) 안에서 멈춰 있는 시간'
'end'
''
'berth_done  = double(k == 7 && t_berth >= dwell);'
'%  이탈 완료 — 접근점 Rs 안. 선체 전체가 입구 밖으로 나온 뒤에야 다음 구간으로 돈다'
'undock_done = double(k == 6 && sqrt((x_n - ax)^2 + (y_n - ay)^2) <= Rs);'
        }, newline));
    set_param([s '/MissionAux'], 'Position', [260 30 480 820]);
    %  크기를 못 박는다 — 출력이 Unit Delay 를 거쳐 제 입력으로 돌아오는 고리(t_hold -> t_prev …)는
    %  Simulink 가 크기를 추론하지 못한다 ("출력 at_hold 의 차원을 완전히 설정하지 않음")
    setSizes(s, 'MissionAux', {'at_hold','hold_done','hold_go','berth_done','undock_done','x_ref','y_ref', ...
             'hold_kind','psi_aim','psi','t_hold','t_berth','done','jh','t_in','t_al','t_prev','tb_prev','done_prev','jh_prev','ti_prev','ta_prev', ...
             'x_n','y_n','u','v','mode','idx','xd','yd','bay_ready','dwell','Ts'}, '1');
    setSizes(s, 'MissionAux', {'dq'}, '[7 1]');

    add_block('simulink/Discrete/Unit Delay', [s '/THDly'],   'InitialCondition','0', 'SampleTime','Ts_ctrl', 'Position', [600 620 640 650]);
    add_block('simulink/Discrete/Unit Delay', [s '/TBDly'],   'InitialCondition','0', 'SampleTime','Ts_ctrl', 'Position', [600 680 640 710]);
    add_block('simulink/Discrete/Unit Delay', [s '/DoneDly'], 'InitialCondition','0', 'SampleTime','Ts_ctrl', 'Position', [600 740 640 770]);
    add_block('simulink/Discrete/Unit Delay', [s '/JhDly'],   'InitialCondition','0', 'SampleTime','Ts_ctrl', 'Position', [600 800 640 830]);
    add_block('simulink/Discrete/Unit Delay', [s '/TiDly'],   'InitialCondition','0', 'SampleTime','Ts_ctrl', 'Position', [600 860 640 890]);
    add_block('simulink/Discrete/Unit Delay', [s '/TaDly'],   'InitialCondition','0', 'SampleTime','Ts_ctrl', 'Position', [600 920 640 950]);

    outs = {'at_hold','hold_done','hold_go','berth_done','undock_done','x_ref','y_ref','hold_kind','psi_aim'};
    for k = 1:numel(outs)
        add_block('simulink/Signal Routing/Goto', [s '/Go_' outs{k}], 'GotoTag', outs{k}, ...
                  'TagVisibility','global', 'Position', [600 40+60*(k-1) 690 60+60*(k-1)]);
        add_line(s, sprintf('MissionAux/%d', k), ['Go_' outs{k} '/1'], 'autorouting','on');
    end
    for k = 1:numel(ins)
        add_line(s, ['Fr_' ins{k} '/1'], sprintf('MissionAux/%d', k), 'autorouting','on');
    end
    for k = 1:size(cst,1)
        add_line(s, [cst{k,1} '/1'], sprintf('MissionAux/%d', numel(ins) + k), 'autorouting','on');
    end
    nIn = numel(ins) + size(cst,1);
    add_line(s, 'THDly/1',   sprintf('MissionAux/%d', nIn+1), 'autorouting','on');
    add_line(s, 'TBDly/1',   sprintf('MissionAux/%d', nIn+2), 'autorouting','on');
    add_line(s, 'DoneDly/1', sprintf('MissionAux/%d', nIn+3), 'autorouting','on');
    add_line(s, 'JhDly/1',   sprintf('MissionAux/%d', nIn+4), 'autorouting','on');
    add_line(s, 'TiDly/1',   sprintf('MissionAux/%d', nIn+5), 'autorouting','on');
    add_line(s, 'TaDly/1',   sprintf('MissionAux/%d', nIn+6), 'autorouting','on');
    no = numel(outs);
    add_line(s, sprintf('MissionAux/%d', no+1), 'THDly/1',   'autorouting','on');
    add_line(s, sprintf('MissionAux/%d', no+2), 'TBDly/1',   'autorouting','on');
    add_line(s, sprintf('MissionAux/%d', no+3), 'DoneDly/1', 'autorouting','on');
    add_line(s, sprintf('MissionAux/%d', no+4), 'JhDly/1',   'autorouting','on');
    add_line(s, sprintf('MissionAux/%d', no+5), 'TiDly/1',   'autorouting','on');
    add_line(s, sprintf('MissionAux/%d', no+6), 'TaDly/1',   'autorouting','on');

    %  정지 시간 두 개를 로그로 — out.tp_hold_t · out.tp_berth_t
    lg = {sprintf('MissionAux/%d', no+1),'tp_hold_t'; sprintf('MissionAux/%d', no+2),'tp_berth_t'};
    for k = 1:2
        add_block('simulink/Sinks/To Workspace', [s '/Log_' lg{k,2}], 'VariableName', lg{k,2}, ...
                  'SaveFormat','Timeseries', 'SampleTime','-1', 'Position', [760 400+50*k 860 420+50*k]);
        add_line(s, lg{k,1}, ['Log_' lg{k,2} '/1'], 'autorouting','on');
    end
    fprintf('  MissionAux: 위치유지·선석·이탈 판단과 기준점 상자를 더함\n');

    if standalone
        save_system(m);
        close_system(m, 0);
        fprintf('  %s.slx 저장\n', m);
    end
end

% =====================================================================
% BAYPICK — /dock/bay (geometry_msgs/Point, bay_picker.py) 를 받아 베이를 한 번 잡는다
%   x = 베이 중심 동 (월드 ENU x),  z = 1 결정됨.  미션 동 = x - origin_east (Nav 와 같은 자)
%   낸다: dock_q_sel (BerthRef · MissionAux), psi_look (ModeSwitch), bay_ready (MissionAux), bay_e (로그)
% =====================================================================
function addBayPick(m)
    b  = find_system(m, 'SearchDepth', 1, 'Type', 'block');
    P  = cell2mat(get_param(b, 'Position'));
    x0 = min(P(:,1));  y0 = max(P(:,4)) + 120;
    s  = [m '/BayPick'];
    add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', [x0 y0 x0+200 y0+100]);
    Simulink.SubSystem.deleteContents(s);
    set_param(s, 'BackgroundColor', '[0.90,0.85,1.00]');      % 연보라 = ROS

    add_block('ros2lib/Subscribe', [s '/BaySub'], 'Position', [40 40 170 140]);
    set_param([s '/BaySub'], 'topicSource','Specify your own', ...
        'topic','/dock/bay', 'messageType','geometry_msgs/Point', 'sampleTime','Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Selector', [s '/SelBay'], 'Position', [230 80 270 140]);
    set_param([s '/SelBay'], 'OutputSignals', 'x,z');

    %  메시지 나이 — AvoidSeam 과 같은 꼴. IsNew 가 오면 0 으로, 안 오면 Ts 씩 늘어난다
    add_block('simulink/Sources/Constant', [s '/One'], 'Value','1', 'Position', [230 180 270 200]);
    add_block('simulink/Discrete/Discrete-Time Integrator', [s '/Age'], 'Position', [320 170 380 230]);
    set_param([s '/Age'], 'IntegratorMethod','Integration: Forward Euler', ...
        'SampleTime','Ts_ctrl', 'ExternalReset','level', 'InitialCondition','0');
    add_block('simulink/Sources/Constant', [s '/TimeOut'], 'Value','bay_timeout', 'Position', [320 250 400 270]);
    add_block('simulink/Logic and Bit Operations/Relational Operator', [s '/Fresh'], ...
        'Operator','<', 'Position', [440 180 470 240]);
    add_block('simulink/Signal Attributes/Data Type Conversion', [s '/ToD'], ...
        'OutDataTypeStr','double', 'Position', [500 195 540 225]);

    fr = {'mode','x_n','y_n'};
    for k = 1:3
        add_block('simulink/Signal Routing/From', [s '/Fr_' fr{k}], 'GotoTag', fr{k}, ...
                  'Position', [230 300+40*(k-1) 300 320+40*(k-1)]);
    end
    cst = {'DQ','dock_q'; 'BE','bay_east'; 'BL','bay_look'; 'OE','origin_east'; ...
           'ON','bay_on'; 'BW','bay_wait'; 'TS','Ts_ctrl'};
    for k = 1:size(cst,1)
        add_block('simulink/Sources/Constant', [s '/' cst{k,1}], 'Value', cst{k,2}, ...
                  'Position', [230 430+40*(k-1) 310 450+40*(k-1)]);
    end

    add_block('simulink/User-Defined Functions/MATLAB Function', [s '/BaySel'], ...
              'Position', [620 40 820 780]);
    setFcn(s, 'BaySel', strjoin({
'function [dq_sel, psi_look, bay_ready, bay_e, got, t5] = BaySel( ...'
'         bx, bz, fresh, mode, x_n, y_n, dq, beast, blook, orgE, on, wait, Ts, bay_prev, got_prev, t5_prev)'
'%#codegen'
'% 카메라가 고른 베이를 **한 번** 잡아 접안값 dock_q 의 동 좌표만 바꾼다 (patch_tp_mission).'
'%   잡는 때 — WpFollow(1) · Hold(5) 동안, 즉 도킹을 시작하기 전. 시작한 뒤에는 바꾸지 않는다'
'%   got  0 아직 · 1 카메라로 잡음 · 0.6 못 잡은 채 도킹 시작 (기본 베이로 굳힘)'
'k   = round(mode);'
'got = got_prev;'
'bay = bay_prev;'
'if got < 0.5, bay = dq(2); end            % 기본 베이 = termproject_setup 의 dock_east'
'pre = (k == 1 || k == 5);'
'if on > 0.5 && got < 0.5 && pre && fresh > 0.5 && bz > 0.5'
'    e = bx - orgE;                         % 월드 ENU x -> 미션 동'
'    [~, j] = min(abs(beast(:) - e));'
'    bay = beast(j);  got = 1;'
'elseif got < 0.5 && ~pre'
'    got = 0.6;'
'end'
''
't5 = 0;'
'if k == 5, t5 = t5_prev + Ts; end         % 위치유지에 머문 시간'
'bay_ready = double(on < 0.5 || got > 0.5 || t5 >= wait);'
''
'dq_sel = dq(:);  dq_sel(2) = bay;'
'bay_e  = bay;'
'%  위치유지 중 바라볼 곳 — 구조물 가운데 (북 blook, 동 = 베이 중심들의 평균)'
'psi_look = atan2(mean(beast) - y_n, blook - x_n);'
        }, newline));
    set_param([s '/BaySel'], 'Position', [620 40 820 780]);
    setSizes(s, 'BaySel', {'psi_look','bay_ready','bay_e','got','t5','bay_prev','got_prev','t5_prev', ...
             'bx','bz','fresh','mode','x_n','y_n','blook','orgE','on','wait','Ts'}, '1');
    setSizes(s, 'BaySel', {'dq_sel'}, '[7 1]');

    dl = {'BayDly','dock_q(2)'; 'GotDly','0'; 'T5Dly','0'};
    for k = 1:3
        add_block('simulink/Discrete/Unit Delay', [s '/' dl{k,1}], 'InitialCondition', dl{k,2}, ...
                  'SampleTime','Ts_ctrl', 'Position', [900 560+60*(k-1) 940 590+60*(k-1)]);
    end

    outs = {'dock_q_sel','psi_look','bay_ready','bay_e'};
    for k = 1:numel(outs)
        add_block('simulink/Signal Routing/Goto', [s '/Go_' outs{k}], 'GotoTag', outs{k}, ...
                  'TagVisibility','global', 'Position', [900 60+70*(k-1) 990 80+70*(k-1)]);
    end
    add_block('simulink/Sinks/To Workspace', [s '/Log_tp_bay'], 'VariableName','tp_bay', ...
              'SaveFormat','Timeseries', 'SampleTime','-1', 'Position', [1040 270 1140 290]);

    lnk = @(a, c) add_line(s, a, c, 'autorouting','on');
    lnk('BaySub/2', 'SelBay/1');
    lnk('One/1',    'Age/1');
    lnk('BaySub/1', 'Age/2');
    lnk('Age/1',    'Fresh/1');
    lnk('TimeOut/1','Fresh/2');
    lnk('Fresh/1',  'ToD/1');
    lnk('SelBay/1', 'BaySel/1');
    lnk('SelBay/2', 'BaySel/2');
    lnk('ToD/1',    'BaySel/3');
    for k = 1:3, lnk(['Fr_' fr{k} '/1'], sprintf('BaySel/%d', 3 + k)); end
    for k = 1:size(cst,1), lnk([cst{k,1} '/1'], sprintf('BaySel/%d', 6 + k)); end
    lnk('BayDly/1', 'BaySel/14');
    lnk('GotDly/1', 'BaySel/15');
    lnk('T5Dly/1',  'BaySel/16');
    for k = 1:numel(outs), lnk(sprintf('BaySel/%d', k), ['Go_' outs{k} '/1']); end
    lnk('BaySel/4', 'Log_tp_bay/1');
    lnk('BaySel/4', 'BayDly/1');
    lnk('BaySel/5', 'GotDly/1');
    lnk('BaySel/6', 'T5Dly/1');
    fprintf('  BayPick   : /dock/bay 로 베이를 고르는 상자를 더함\n');
end

function s = add_state(ch, name, mode, pos)
    s = Stateflow.State(ch);
    s.Name = name;
    s.LabelString = sprintf('%s\nen: mode = %d;', name, mode);
    s.Position = pos;
end

function t = add_tr(ch, src, dst, label)
    t = Stateflow.Transition(ch);
    t.Source = src;  t.Destination = dst;
    t.LabelString = label;
end

function s = one(ch, kind, name)
    s = ch.find('-isa', ['Stateflow.' kind], 'Name', name);
    assert(numel(s) == 1, '%s 상태를 %d 개 찾았다', name, numel(s));
end

function t = one_tr(ch, label)
    T = ch.find('-isa','Stateflow.Transition');
    t = T(strcmp(strtrim({T.LabelString}), label));
    assert(numel(t) == 1, '전이 %s 를 %d 개 찾았다', label, numel(t));
end

function setSizes(sys, name, names, sz)
    S  = sfroot;
    ch = S.find('-isa','Stateflow.EMChart', 'Path', [sys '/' name]);
    for k = 1:numel(names)
        d = ch.find('-isa','Stateflow.Data', 'Name', names{k});
        assert(numel(d) == 1, '%s/%s 에 %s 가 없다', sys, name, names{k});
        d.Props.Array.Size = sz;
    end
end

function setFcn(sys, name, code)
    fpos = get_param([sys '/' name], 'Position');
    S  = sfroot;
    ch = S.find('-isa','Stateflow.EMChart', 'Path', [sys '/' name]);
    ch.Script = code;
    set_param([sys '/' name], 'Position', fpos);
end

function h = find_tag(m, type, tag)
    try
        h = find_system(m, 'MatchFilter', @Simulink.match.allVariants, ...
                        'LookUnderMasks','all', 'FollowLinks','on', ...
                        'BlockType', type, 'GotoTag', tag);
    catch
        h = find_system(m, 'LookUnderMasks','all', 'FollowLinks','on', ...
                        'BlockType', type, 'GotoTag', tag);
    end
end
