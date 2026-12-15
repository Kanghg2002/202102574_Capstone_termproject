function build_tp_avoid()
% BUILD_TP_AVOID  termproject.slx 에 이음새 둘(카메라 게이트 · 라이다 회피)을 붙여 termproject_oa.slx 를 만든다.
%
%   >> termproject_setup        % 설정 (gate_* · oa_* 포함)
%   >> build_tp_avoid           % termproject.slx -> termproject_oa.slx
%
%   원본 termproject.slx 는 건드리지 않는다. 복사본에만 붙인다 — 다시 만들려면
%   이 스크립트를 한 번 더 돌리면 된다 (termproject_oa.slx 를 지우고 새로 짓는다).
%
%   선수각 명령이 지나는 길 — 9주차 AvoidSeam 을 두 번 이어 붙인 꼴이다
%
%     Mission(모드 선택기) --psi_mode--> GateSeam --psi_sel--> AvoidSeam --psi_ref--> InnerLoop
%                                          ^                      ^
%                          /gate/command · /gate/flag    /vfh/command · /vfh/oa_flag
%                          (카메라, gate_follower.py)    (라이다, run_ca_nodes.sh)
%
%   이음새마다 판단 = flag AND 명령이 timeout 안에 옴 AND mode == 1 (WpFollow)
%                    AND legs(1) <= idx <= legs(2) AND on
%     GateSeam   gate_timeout · gate_legs · gate_on   (기본 구간 1 = 출발점 -> WP1)
%     AvoidSeam  oa_timeout   · oa_legs   · oa_on     (기본 구간 2 부터)
%   psi_ref 태그를 받던 곳(InnerLoop · Logging · Animate)은 그대로 둔다.
%
%   그 밖에 바꾸는 곳
%     OuterLoop 안의 u_ref 앞에 PickU — 회피 중(oa)에만 회피 속력 u_oa. 게이트 구간은 u_ref 그대로
%     GoalPublisher — 지금 쫓는 웨이포인트를 월드 ENU 로 /usv/state/goal_enu 에 (회피기가 쓴다)
%     OALog — 이음새 신호를 out.tp_* 로
%
%   접안·로이터 중에는 두 이음새 모두 꺼진다 (mode == 1 조건).
%
%   실행 순서
%     WSL 1 :  cd .../60-텀프로젝트/TP_haeyang && bash run_haeyang.sh
%     WSL 2 :  cd .../60-텀프로젝트/TP_vrx_lite && python3 gate_follower.py
%     WSL 3 :  cd .../10-주차별-강의자료/W09_vrx_lite && bash run_ca_nodes.sh   (장애물 구간을 쓸 때)
%     MATLAB:  termproject_setup  ->  termproject_oa.slx 를 열고 Run

    here = fileparts(mfilename('fullpath'));
    cd(here);

    src = 'termproject';
    m   = 'termproject_oa';

    need = {'dock_q','Ts_ctrl','oa_on','oa_timeout','oa_legs', ...
            'gate_on','gate_timeout','gate_legs','hold_q','dock_dwell','bay_on','bay_east','bay_look','bay_wait','bay_timeout','obs_q','loiter_R', ...
            'wp_north','wp_east','origin_north','origin_east'};
    for k = 1:numel(need)
        if evalin('base', sprintf('~exist(''%s'',''var'')', need{k}))
            error('build_tp_avoid:nosetup', ...
                  '먼저 termproject_setup 을 실행하십시오 (%s 가 없음).', need{k});
        end
    end

    srcFile = fullfile(here, [src '.slx']);
    dstFile = fullfile(here, [m '.slx']);
    assert(isfile(srcFile), '원본 모델이 없다: %s', srcFile);

    try, close_system(m, 0);   catch, end
    try, close_system(src, 0); catch, end
    if isfile(dstFile), delete(dstFile); end

    load_system(srcFile);
    save_system(src, dstFile);       % 다른 이름으로 저장 — 원본 파일은 그대로다
    load_system('ros2lib');

    % --- 0) 미리 확인 ----------------------------------------------------
    for t = {'psi_mode','psi_sel','psi_gate','gate','psi_oa','oa','u_oa'}
        assert(isempty(find_tag(m, 'Goto', t{1})), ...
               '이미 %s 태그가 있다 — 원본이 이미 이음새 모델인지 확인할 것', t{1});
    end
    for t = {'mode','idx'}
        assert(numel(find_tag(m, 'Goto', t{1})) == 1, '%s 태그를 찾지 못했다', t{1});
    end

    % --- 0.5) 로이터 지점 여럿 (loiter_wp 벡터) — patch_tp_loiter.m -------
    patch_tp_loiter(m);

    % --- 0.6) 임무 순서 — 위치유지 -> 도킹 -> 이탈 -> 나머지 (patch_tp_mission.m)
    patch_tp_mission(m);

    % --- 0.7) 장애물 구간 — 구간별 LOS 값 · 감속 · 끝나면 정지 (patch_tp_obs.m)
    patch_tp_obs(m);

    % --- 1) 모드 선택기의 선수각을 psi_mode 로 ----------------------------
    g = find_tag(m, 'Goto', 'psi_ref');
    assert(numel(g) == 1, 'psi_ref Goto 가 %d 개다 (1 개여야 한다)', numel(g));
    set_param(g{1}, 'GotoTag', 'psi_mode');
    set_param(g{1}, 'Name',    'Go_psi_mode');

    % --- 새 상자를 둘 자리 — 기존 도면 아래 -------------------------------
    b  = find_system(m, 'SearchDepth', 1, 'Type', 'block');
    P  = cell2mat(get_param(b, 'Position'));
    x0 = min(P(:,1));
    y0 = max(P(:,4)) + 150;

    % --- 2) 이음새 둘 -----------------------------------------------------
    gate = struct('name','GateSeam', 'cmdTopic','/gate/command', 'flagTopic','/gate/flag', ...
                  'inTag','psi_mode', 'outTag','psi_sel', 'angTag','psi_gate', ...
                  'flagTag','gate', 'speedTag','', ...
                  'timeoutVar','gate_timeout', 'legsVar','gate_legs', 'onVar','gate_on');
    oa   = struct('name','AvoidSeam', 'cmdTopic','/vfh/command', 'flagTopic','/vfh/oa_flag', ...
                  'inTag','psi_sel', 'outTag','psi_ref', 'angTag','psi_oa', ...
                  'flagTag','oa', 'speedTag','u_oa', ...
                  'timeoutVar','oa_timeout', 'legsVar','oa_legs', 'onVar','oa_on');
    addSeam(m, gate, [x0      y0 x0+220  y0+140]);
    addSeam(m, oa,   [x0+320  y0 x0+540  y0+140]);

    % --- 3) 속력 — 회피 중에만 회피 속력 ----------------------------------
    addPickU(m);

    % --- 4) 목표점 발행 · 로깅 --------------------------------------------
    addGoalPublisher(m, [x0+640 y0 x0+840  y0+100]);
    addOALog(m,         [x0+940 y0 x0+1120 y0+100]);

    % --- 5) 확인 — 태그는 하나씩만 ----------------------------------------
    for t = {'psi_mode','psi_sel','psi_ref','psi_gate','gate','psi_oa','oa','u_oa'}
        n = numel(find_tag(m, 'Goto', t{1}));
        assert(n == 1, '%s Goto 가 %d 개다', t{1}, n);
    end

    % --- 6) 콜백 — termproject_setup 을 부르고, 모델 이름을 바르게 -------
    %  W08_dock_init/done 은 이름에 'vrx' 가 들어 있으면 VRX 안내를 찍는다
    label = 'termproject_oa_vrx';
    init = sprintf([ ...
        'if ~exist(''W08_dock_init'',''file''), addpath(fileparts(get_param(''%s'',''FileName''))); end, ' ...
        'if ~(exist(''dock_q'',''var'') && exist(''oa_on'',''var'') && exist(''gate_on'',''var'') && exist(''hold_q'',''var'') && exist(''dock_dwell'',''var'') && exist(''bay_on'',''var'') && exist(''obs_q'',''var'') && exist(''loiter_R'',''var'') && exist(''Ts_ctrl'',''var'')), ' ...
        'setappdata(0,''W08_dock_skip_run'',true); termproject_setup; end, ' ...
        'W08_dock_init(''%s'')'], m, label);
    stop = sprintf('W08_dock_done(''%s'')', label);
    set_param(m, 'InitFcn', init, 'StopFcn', stop);

    try
        add_block('built-in/Note', [m '/n_oa'], 'Position', [x0 y0-60 x0 y0-60], 'Text', ...
            ['이음새 둘 (build_tp_avoid.m) — 9주차 AvoidSeam 과 같은 방식' newline ...
             'psi_mode -> GateSeam(카메라 게이트) -> psi_sel -> AvoidSeam(라이다 회피) -> psi_ref' newline ...
             '각 이음새: flag AND 명령 신선 AND mode==1 AND legs 구간 AND on 일 때만 끼어든다' newline ...
             '실행 전: (1) VRX  (2) gate_follower.py  (3) run_ca_nodes.sh  (4) termproject_setup']);
    catch
    end

    save_system(m);
    close_system(m, 0);
    fprintf('\n완료: %s.slx 생성 (원본 %s.slx 는 그대로)\n', m, src);
    fprintf('  실행: VRX -> gate_follower.py -> (run_ca_nodes.sh) -> termproject_setup -> %s Run\n', m);
end

% =====================================================================
% 이음새 — 어느 선수각(·속력)을 쓸 것인가.  9주차 AvoidSeam 과 같은 꼴
%
%   c.inTag    받는 선수각 태그 (앞 단계의 명령)
%   c.outTag   내는 선수각 태그
%   c.angTag   파이썬 명령을 NED 로 바꾼 것 (로깅용)
%   c.flagTag  판단 oa (0/1)
%   c.speedTag 파이썬 속력 linear.x 를 낼 태그. '' 이면 속력은 받지 않는다
% =====================================================================
function addSeam(m, c, pos)
    s = new_subsys(m, c.name, pos, '[0.80,0.88,1.00]');   % 파랑 = 유도

    % ---- 명령 : angular.z = ENU 절대 방위각 (linear.x = 속력) ----
    add_block('ros2lib/Subscribe', [s '/CmdSub'], 'Position', [60 40 190 140]);
    set_param([s '/CmdSub'], 'topicSource','Specify your own', ...
        'topic', c.cmdTopic, 'messageType','geometry_msgs/Twist', 'sampleTime','Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Selector', [s '/SelCmd'], 'Position', [260 90 300 150]);
    if isempty(c.speedTag)
        set_param([s '/SelCmd'], 'OutputSignals', 'angular.z');
        angPort = 'SelCmd/1';
    else
        set_param([s '/SelCmd'], 'OutputSignals', 'linear.x,angular.z');
        angPort = 'SelCmd/2';
    end
    add_block('simulink/User-Defined Functions/Fcn', [s '/EnuToNed'], 'Position', [360 125 500 155]);
    set_param([s '/EnuToNed'], 'Expr', 'atan2(sin(pi/2-u), cos(pi/2-u))');

    % ---- 깃발 ----
    add_block('ros2lib/Subscribe', [s '/FlagSub'], 'Position', [60 220 190 280]);
    set_param([s '/FlagSub'], 'topicSource','Specify your own', ...
        'topic', c.flagTopic, 'messageType','std_msgs/Bool', 'sampleTime','Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Selector', [s '/SelFlag'], 'Position', [260 235 300 265]);
    set_param([s '/SelFlag'], 'OutputSignals', 'data');

    % ---- 명령의 나이 : 새 메시지가 오면 0 으로, 안 오면 Ts 씩 늘어난다 ----
    add_block('simulink/Sources/Constant', [s '/One'], 'Value','1', 'Position', [260 320 300 340]);
    add_block('simulink/Discrete/Discrete-Time Integrator', [s '/Age'], 'Position', [360 310 420 370]);
    set_param([s '/Age'], 'IntegratorMethod','Integration: Forward Euler', ...
        'SampleTime','Ts_ctrl', 'ExternalReset','level', 'InitialCondition','0');
    add_block('simulink/Sources/Constant', [s '/TimeOut'], 'Value', c.timeoutVar, 'Position', [360 390 440 410]);
    add_block('simulink/Logic and Bit Operations/Relational Operator', [s '/Fresh'], ...
        'Operator','<', 'Position', [480 320 510 380]);

    % ---- 조건 셋 : 모드 · 구간 · 켜기 ----
    add_block('simulink/Signal Routing/From', [s '/Fr_mode'], 'GotoTag','mode', 'Position', [60 450 130 470]);
    add_block('simulink/Signal Routing/From', [s '/Fr_idx'],  'GotoTag','idx',  'Position', [60 520 130 540]);
    add_block('simulink/Sources/Constant',    [s '/On'],      'Value', c.onVar, 'Position', [60 620 130 640]);
    cmp(s, 'IsWp',  '<',  '1.5',                    [260 445 330 475]);
    cmp(s, 'LegLo', '>=', [c.legsVar '(1)'],        [260 505 330 535]);
    cmp(s, 'LegHi', '<=', [c.legsVar '(2)'],        [260 555 330 585]);
    cmp(s, 'IsOn',  '>=', '0.5',                    [260 615 330 645]);

    add_block('simulink/Logic and Bit Operations/Logical Operator', [s '/Take'], ...
        'Operator','AND', 'Inputs','6', 'Position', [600 220 640 520]);
    add_block('simulink/Signal Attributes/Data Type Conversion', [s '/ToD'], ...
        'OutDataTypeStr','double', 'Position', [690 355 740 385]);

    % ---- 고른다 : 1번 = 파이썬 명령, 2번 = 판단, 3번 = 앞 단계의 선수각 ----
    add_block('simulink/Signal Routing/From', [s '/Fr_in'], 'GotoTag', c.inTag, 'Position', [690 470 760 490]);
    add_block('simulink/Signal Routing/Switch', [s '/Pick'], 'Position', [820 120 860 500]);
    set_param([s '/Pick'], 'Criteria','u2 >= Threshold', 'Threshold','0.5');

    go(s, 'Go_out',  c.outTag,  [920 300 1000 320]);
    go(s, 'Go_ang',  c.angTag,  [920 130 1000 150]);
    go(s, 'Go_flag', c.flagTag, [920 360 1000 380]);

    % ---- 배선 ----
    ln(s, 'CmdSub/2',  'SelCmd/1');
    ln(s, angPort,     'EnuToNed/1');
    if ~isempty(c.speedTag)
        go(s, 'Go_speed', c.speedTag, [920 60 1000 80]);
        ln(s, 'SelCmd/1', 'Go_speed/1');
    end
    ln(s, 'FlagSub/2', 'SelFlag/1');
    ln(s, 'One/1',     'Age/1');
    ln(s, 'CmdSub/1',  'Age/2');          % IsNew -> 되묶기 (level)
    ln(s, 'Age/1',     'Fresh/1');
    ln(s, 'TimeOut/1', 'Fresh/2');
    ln(s, 'Fr_mode/1', 'IsWp/1');
    ln(s, 'Fr_idx/1',  'LegLo/1');
    ln(s, 'Fr_idx/1',  'LegHi/1');
    ln(s, 'On/1',      'IsOn/1');
    ln(s, 'SelFlag/1', 'Take/1');
    ln(s, 'Fresh/1',   'Take/2');
    ln(s, 'IsWp/1',    'Take/3');
    ln(s, 'LegLo/1',   'Take/4');
    ln(s, 'LegHi/1',   'Take/5');
    ln(s, 'IsOn/1',    'Take/6');
    ln(s, 'Take/1',    'ToD/1');
    ln(s, 'EnuToNed/1','Pick/1');
    ln(s, 'ToD/1',     'Pick/2');
    ln(s, 'Fr_in/1',   'Pick/3');
    ln(s, 'Pick/1',    'Go_out/1');
    ln(s, 'EnuToNed/1','Go_ang/1');
    ln(s, 'ToD/1',     'Go_flag/1');

    set_param(s, 'Description', sprintf( ...
        ['%s = %s ? %s : %s.  %s = flag(%s) AND (명령 나이 < %s) AND mode==1 ' ...
         'AND %s 구간 AND %s.  %s 의 angular.z 는 ENU 절대 방위각이다.'], ...
        c.outTag, c.flagTag, c.angTag, c.inTag, c.flagTag, c.flagTopic, ...
        c.timeoutVar, c.legsVar, c.onVar, c.cmdTopic));
end

% =====================================================================
% OUTERLOOP 안 — u_cmd 의 u_ref 가지에 회피 속력 스위치
% =====================================================================
function addPickU(m)
    ol = [m '/OuterLoop'];
    assert(~isempty(find_system(ol, 'SearchDepth',1, 'Name','URf')),     'OuterLoop/URf 가 없다');
    assert(~isempty(find_system(ol, 'SearchDepth',1, 'Name','GateFwd')), 'OuterLoop/GateFwd 가 없다');

    p = get_param([ol '/URf'], 'Position');
    delete_line(ol, 'URf/1', 'GateFwd/1');
    set_param([ol '/URf'], 'Position', p + [-200 60 -200 60]);

    add_block('simulink/Signal Routing/From', [ol '/Fr_u_oa'], 'GotoTag','u_oa', ...
              'Position', [p(1)-200 p(2)-60 p(1)-130 p(2)-40]);
    add_block('simulink/Signal Routing/From', [ol '/Fr_oa'],   'GotoTag','oa', ...
              'Position', [p(1)-200 p(2)-10 p(1)-130 p(2)+10]);
    add_block('simulink/Signal Routing/Switch', [ol '/PickU'], ...
              'Position', [p(1) p(2)-60 p(1)+40 p(4)+60]);
    set_param([ol '/PickU'], 'Criteria','u2 >= Threshold', 'Threshold','0.5');

    %  회피 속력은 그 구간의 목표 속력을 넘지 않게 — 장애물 구간 u_obs (patch_tp_obs)
    add_block('simulink/Signal Routing/From', [ol '/Fr_u_ref_sel'], 'GotoTag','u_ref_sel', ...
              'Position', [p(1)-200 p(2)-110 p(1)-130 p(2)-90]);
    add_block('simulink/Math Operations/MinMax', [ol '/CapU'], 'Function','min', 'Inputs','2', ...
              'Position', [p(1)-90 p(2)-90 p(1)-50 p(2)-40]);
    ln(ol, 'Fr_u_oa/1',      'CapU/1');
    ln(ol, 'Fr_u_ref_sel/1', 'CapU/2');
    ln(ol, 'CapU/1',    'PickU/1');      % 1번 : 회피 속력 (상한 u_ref_sel)
    ln(ol, 'Fr_oa/1',   'PickU/2');      % 2번 : 판단
    ln(ol, 'URf/1',     'PickU/3');      % 3번 : 평상 속력
    ln(ol, 'PickU/1',   'GateFwd/1');
    try, Simulink.BlockDiagram.arrangeSystem(ol); catch, end
end

% =====================================================================
% GOALPUBLISHER — 파이썬 회피기에게 목표점을 (월드 ENU)
% =====================================================================
function addGoalPublisher(m, pos)
    s = new_subsys(m, 'GoalPublisher', pos, '[0.90,0.85,1.00]');   % 연보라 = ROS

    add_block('simulink/Signal Routing/From', [s '/Fr_idx'], 'GotoTag','idx', 'Position', [60 60 130 80]);
    add_block('simulink/Sources/Constant', [s '/wn'],   'Value','wp_north',     'Position', [60 110 150 130]);
    add_block('simulink/Sources/Constant', [s '/we'],   'Value','wp_east',      'Position', [60 160 150 180]);
    add_block('simulink/Sources/Constant', [s '/orgN'], 'Value','origin_north', 'Position', [60 210 150 230]);
    add_block('simulink/Sources/Constant', [s '/orgE'], 'Value','origin_east',  'Position', [60 260 150 280]);

    add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Goal'], 'Position', [250 50 400 290]);
    setFcn(s, 'Goal', strjoin({
'function [ex, ey] = Goal(idx, wn, we, orgN, orgE)'
'%#codegen'
'% 지금 쫓는 구간의 끝점을 월드 ENU 로 바꾼다.'
'%   idx 는 구간 시작 번호다 (구간 idx 는 WP idx -> WP idx+1). 목표는 끝점 idx+1 이다'
'%   Nav 가 x_n = ENU y - origin_north 로 바꾸므로 거꾸로 더한다'
'n  = numel(wn);'
'k  = min(max(round(idx), 1) + 1, n);'
'ex = we(k) + orgE;'
'ey = wn(k) + orgN;'
    }, newline));

    add_block('ros2lib/Blank Message', [s '/BlankGoal'], 'Position', [460 40 560 80]);
    set_param([s '/BlankGoal'], 'entityType','geometry_msgs/Point', ...
        'messageType','geometry_msgs/Point', 'SampleTime','Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Assignment', [s '/AsgGoal'], 'Position', [620 40 700 160]);
    set_param([s '/AsgGoal'], 'AssignedSignals', 'x,y');
    add_block('ros2lib/Publish', [s '/PubGoal'], 'Position', [760 80 880 120]);
    set_param([s '/PubGoal'], 'topicSource','Specify your own', ...
        'topic','/usv/state/goal_enu', 'messageType','geometry_msgs/Point');

    ln(s, 'Fr_idx/1', 'Goal/1');
    ln(s, 'wn/1',     'Goal/2');
    ln(s, 'we/1',     'Goal/3');
    ln(s, 'orgN/1',   'Goal/4');
    ln(s, 'orgE/1',   'Goal/5');
    ln(s, 'BlankGoal/1', 'AsgGoal/1');
    ln(s, 'Goal/1',      'AsgGoal/2');
    ln(s, 'Goal/2',      'AsgGoal/3');
    ln(s, 'AsgGoal/1',   'PubGoal/1');
end

% =====================================================================
% 회피 신호 로깅 — out.tp_oa 등으로 나온다
% =====================================================================
function addOALog(m, pos)
    s = new_subsys(m, 'OALog', pos, '[0.90,0.90,0.90]');   % 회색 = 로깅
    tags = {'psi_mode','gate','psi_gate','psi_sel','oa','psi_oa','psi_ref','u_oa'};
    for k = 1:numel(tags)
        y = 40 + (k-1)*50;
        add_block('simulink/Signal Routing/From', [s '/Fr_' tags{k}], 'GotoTag', tags{k}, ...
                  'Position', [60 y 130 y+20]);
        add_block('simulink/Sinks/To Workspace', [s '/Log_' tags{k}], ...
                  'Position', [220 y 320 y+20], 'VariableName', ['tp_' tags{k}], ...
                  'SaveFormat','Timeseries', 'SampleTime','-1');
        ln(s, ['Fr_' tags{k} '/1'], ['Log_' tags{k} '/1']);
    end
end

% =====================================================================
% 도우미
% =====================================================================
function s = new_subsys(m, name, pos, colour)
    s = [m '/' name];
    add_block('simulink/Ports & Subsystems/Subsystem', s, 'Position', pos);
    Simulink.SubSystem.deleteContents(s);
    set_param(s, 'BackgroundColor', colour);
end

function cmp(s, name, op, c, pos)
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [s '/' name], ...
              'Position', pos, 'relop', op, 'const', c);
end

function go(s, name, tag, pos)
    add_block('simulink/Signal Routing/Goto', [s '/' name], 'GotoTag', tag, ...
              'TagVisibility','global', 'Position', pos);
end

function ln(s, a, b)
    add_line(s, a, b, 'autorouting', 'on');
end

function setFcn(sys, name, code)
    fpos = get_param([sys '/' name], 'Position');
    S  = sfroot;
    ch = S.find('-isa','Stateflow.EMChart', 'Path', [sys '/' name]);
    ch.Script = code;
    set_param([sys '/' name], 'Position', fpos);
end

function h = find_tag(m, type, tag)
%  MatchFilter 를 주지 않으면 R2024 이후 Variant 경고가 뜬다. 이 모델에는 Variant 가 없으므로
%  모든 선택지를 찾게 둔다. 옛 버전(MatchFilter 없음)에서는 예전 방식으로
    try
        h = find_system(m, 'MatchFilter', @Simulink.match.allVariants, ...
                        'LookUnderMasks','all', 'FollowLinks','on', ...
                        'BlockType', type, 'GotoTag', tag);
    catch
        h = find_system(m, 'LookUnderMasks','all', 'FollowLinks','on', ...
                        'BlockType', type, 'GotoTag', tag);
    end
end
