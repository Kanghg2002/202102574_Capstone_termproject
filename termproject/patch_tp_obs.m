function patch_tp_obs(m)
% PATCH_TP_OBS  장애물 구간(요구조건 3-5)을 위한 세 가지 — 구간별 LOS 값, 감속, 끝나면 정지.
%
%   >> patch_tp_obs('termproject')       % 파일을 열어 고치고 저장한다
%   build_tp_avoid 는 termproject_oa 를 만들 때 이것을 스스로 부른다 (addPickU 보다 먼저)
%   설정은 termproject_setup 15절의 obs_q = [obs_leg0; Delta_obs; R_obs; u_obs; finish_stop]
%
%   경로 — 마지막 웨이포인트(위치유지 WP2) 뒤에 장애물 구간 경유점 14 개를 붙인다 (1절).
%     경유점은 TP_haeyang/passable.py 가 낸 **장애물에서 가장 먼 길**을 1 m 오차로 줄인 꺾임점이다.
%     그 길 위에서 9주차 VFH 이음새(AvoidSeam)가 켜져 있어 라이다로 본 장애물을 피한다.
%
%   고치는 곳
%     1. WpManager — 구간 k >= obs_leg0 이면 Delta · R 을 Delta_obs · R_obs 로
%        (Delta 10 · R 5 로는 차단벽 끝에서 모서리를 깎아 선체가 닿는다. 파이썬 모의시험)
%     2. OuterLoop/URf — 상수 u_ref 를 From u_ref_sel 로. 장애물 구간에서는 u_obs
%     3. ObsZone 상자 — u_ref_sel 을 내고, Finish(4) 에 finish_stop 초 머물면 시뮬레이션을 멈춘다

    standalone = ~bdIsLoaded(m);
    if standalone, load_system(m); end

    if ~isempty(find_system(m, 'SearchDepth',1, 'Name','ObsZone'))
        fprintf('  ObsZone   : 이미 고쳐져 있음\n');
        if standalone, close_system(m, 0); end
        return
    end

    S = sfroot;

    % ---- 1) WpManager ----------------------------------------------------
    wm = S.find('-isa','Stateflow.EMChart', '-regexp', 'Path', ['^' m '/.*WpManager$']);
    assert(numel(wm) == 1, 'WpManager 를 %d 개 찾았다', numel(wm));
    code = wm.Script;
    rep = {
        'psi_los = pi_p - atan(y_e / Delta);', ...
        ['Dk = Delta;  Rk = R;' newline ...
         'if k >= obs_q(1)            % 장애물 구간 (patch_tp_obs) — 모서리를 덜 깎게' newline ...
         '    Dk = obs_q(2);  Rk = obs_q(3);' newline ...
         'end' newline ...
         'psi_los = pi_p - atan(y_e / Dk);'];
        'reached = d_next <= R;', 'reached = d_next <= Rk;'};
    for k = 1:size(rep,1)
        assert(count(code, rep{k,1}) == 1, 'WpManager 에서 "%s" 를 찾지 못했다', rep{k,1});
        code = strrep(code, rep{k,1}, rep{k,2});
    end
    wm.Script = code;
    d = Stateflow.Data(wm);  d.Name = 'obs_q';  d.Scope = 'Parameter';
    fprintf('  WpManager : 구간 obs_leg0 부터 Delta_obs · R_obs\n');

    % ---- 3) ObsZone (2 보다 먼저 — u_ref_sel 태그를 만든다) ---------------
    b  = find_system(m, 'SearchDepth', 1, 'Type', 'block');
    P  = cell2mat(get_param(b, 'Position'));
    x0 = min(P(:,1)) + 520;  y0 = max(P(:,4)) + 120;
    s  = [m '/ObsZone'];
    add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', [x0 y0 x0+200 y0+100]);
    Simulink.SubSystem.deleteContents(s);
    set_param(s, 'BackgroundColor', '[0.88,0.80,0.95]');      % 보라 = 미션 판단

    add_block('simulink/Signal Routing/From', [s '/Fr_idx'],  'GotoTag','idx',  'Position', [40 40 110 60]);
    add_block('simulink/Signal Routing/From', [s '/Fr_mode'], 'GotoTag','mode', 'Position', [40 90 110 110]);
    add_block('simulink/Sources/Constant', [s '/OQ'], 'Value','obs_q',   'Position', [40 140 110 160]);
    add_block('simulink/Sources/Constant', [s '/UR'], 'Value','u_ref',   'Position', [40 190 110 210]);
    add_block('simulink/Sources/Constant', [s '/TS'], 'Value','Ts_ctrl', 'Position', [40 240 110 260]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [s '/ObsZone'], 'Position', [200 30 380 300]);
    setFcn(s, 'ObsZone', strjoin({
'function [u_sel, stop, t_fin] = ObsZone(idx, mode, oq, u_ref, Ts, t_prev)'
'%#codegen'
'% oq = obs_q = [obs_leg0; Delta_obs; R_obs; u_obs; finish_stop]   (patch_tp_obs)'
'%   u_sel  장애물 구간(구간 >= obs_leg0)에서는 u_obs, 아니면 u_ref'
'%   stop   Finish(4) 에 finish_stop 초 머물면 1 — 시뮬레이션을 멈춘다 (0 이면 멈추지 않음)'
'u_sel = u_ref;'
'if round(idx) >= oq(1), u_sel = oq(4); end'
't_fin = 0;'
'if round(mode) == 4, t_fin = t_prev + Ts; end'
'stop = double(oq(5) > 0 && t_fin >= oq(5));'
        }, newline));
    set_param([s '/ObsZone'], 'Position', [200 30 380 300]);
    setSizes(s, 'ObsZone', {'u_sel','stop','t_fin','t_prev','idx','mode','u_ref','Ts'}, '1');

    add_block('simulink/Discrete/Unit Delay', [s '/TDly'], 'InitialCondition','0', ...
              'SampleTime','Ts_ctrl', 'Position', [460 240 500 270]);
    add_block('simulink/Signal Routing/Goto', [s '/Go_u_ref_sel'], 'GotoTag','u_ref_sel', ...
              'TagVisibility','global', 'Position', [460 50 550 70]);
    add_block('simulink/Sinks/Stop Simulation', [s '/Stop'], 'Position', [580 135 620 165]);
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/IsStop'], ...
              'relop','>=', 'const','0.5', 'Position', [460 135 520 165]);

    lnk = @(a, c) add_line(s, a, c, 'autorouting','on');
    lnk('Fr_idx/1',  'ObsZone/1');
    lnk('Fr_mode/1', 'ObsZone/2');
    lnk('OQ/1',      'ObsZone/3');
    lnk('UR/1',      'ObsZone/4');
    lnk('TS/1',      'ObsZone/5');
    lnk('TDly/1',    'ObsZone/6');
    lnk('ObsZone/1', 'Go_u_ref_sel/1');
    lnk('ObsZone/2', 'IsStop/1');
    lnk('IsStop/1',  'Stop/1');
    lnk('ObsZone/3', 'TDly/1');
    fprintf('  ObsZone   : 장애물 구간 감속 · Finish 뒤 정지 상자를 더함\n');

    % ---- 2) OuterLoop/URf -> From u_ref_sel -----------------------------
    %  이름은 URf 그대로 둔다 — build_tp_avoid 의 addPickU 가 이 이름으로 찾는다
    ol  = [m '/OuterLoop'];
    urf = [ol '/URf'];
    assert(strcmp(get_param(urf, 'BlockType'), 'Constant'), 'OuterLoop/URf 가 상수가 아니다');
    ph  = get_param(urf, 'PortHandles');
    lh  = get_param(ph.Outport, 'Line');
    dst = get_param(lh, 'DstPortHandle');
    pu  = get_param(urf, 'Position');
    delete_line(lh);
    delete_block(urf);
    add_block('simulink/Signal Routing/From', urf, 'GotoTag','u_ref_sel', 'Position', pu + [-20 0 20 0]);
    fph = get_param(urf, 'PortHandles');
    for k = 1:numel(dst)
        add_line(ol, fph.Outport, dst(k), 'autorouting','on');
    end
    fprintf('  OuterLoop : URf 상수 u_ref -> From u_ref_sel\n');

    if standalone
        save_system(m);
        close_system(m, 0);
        fprintf('  %s.slx 저장\n', m);
    end
end

% =====================================================================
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
