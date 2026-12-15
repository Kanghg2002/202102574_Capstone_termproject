function patch_tp_loiter(m)
% PATCH_TP_LOITER  모델이 로이터 지점을 **여럿** 받게 고친다 (loiter_wp · loiter_xc · loiter_yc · p_c 벡터).
%
%   >> patch_tp_loiter('termproject')       % 파일을 열어 고치고 저장한다
%   build_tp_avoid 는 termproject_oa 를 만들 때 이것을 스스로 부른다 (저장은 build 가 한다)
%
%   고치는 곳 둘 — 둘 다 Guidance 안의 MATLAB Function 이고, 한 줄씩이다
%     WpManager  at_loiter :  (k+1) == loiter_wp      ->  any((k+1) == loiter_wp)
%     LoiterVF   중심·방향 :  x_c, y_c, pc 하나       ->  배에서 **가장 가까운** 중심과 그 지점의 pc
%     WpManager  도착 판정 :  로이터 지점은 R_LOS 대신 loiter_R (더 넓게) — 로이터를 일찍 시작한다
%       R_LOS 5 m = 원 반경이라, 원 위에서 중심을 향한 채 로이터를 시작해 안쪽으로 파고들었다
%       (파이썬 모의시험: 반경 5 m 원인데 1.7 ~ 11.1 m 를 오감). loiter_R 10 m 면 5.2 ~ 10.0 m,
%       WP6 까지 154.5 -> 133.8 s
%
%   상태기계는 고치지 않는다 — WpFollow -> Loiter -> WpFollow 를 이미 몇 번이고 오갈 수 있고,
%   TurnCount 는 로이터를 나갈 때마다 바퀴 수를 0 으로 되돌린다. 그래서 지점마다
%   loiter_turns 바퀴씩 돈다.
%
%   왜 "가장 가까운 중심" 인가
%     로이터 중에는 idx 가 그 로이터 지점 번호에 머문다 (WpManager 는 WpFollow 에서만
%     번호를 올린다). 그래서 idx 로 고를 수도 있지만, 그러려면 LoiterVF 에 포트를 하나
%     더 내고 선을 끌어야 한다. 중심끼리 4 x 반경보다 떨어져 있으면(termproject_setup 이
%     검사한다) 도는 동안 가장 가까운 중심은 언제나 지금 도는 그 원이다 — 포트가 필요 없다.
%
%   숫자 하나(옛 설정)를 넣어도 그대로 돈다 — any(스칼라) · numel(pc)==1 이 옛 동작과 같다.

    standalone = ~bdIsLoaded(m);
    if standalone
        load_system(m);
    end

    S = sfroot;

    % ---- WpManager ----
    ch = S.find('-isa','Stateflow.EMChart', '-regexp', 'Path', ['^' m '/.*WpManager$']);
    assert(numel(ch) == 1, 'WpManager 를 %d 개 찾았다 (1 개여야 한다)', numel(ch));
    code = ch.Script;
    old = 'if reached && ((k+1) == loiter_wp)';
    new = 'if reached && any((k+1) == loiter_wp)   % 로이터 지점 여럿 (patch_tp_loiter)';
    if contains(code, 'any((k+1) == loiter_wp)')
        fprintf('  WpManager : 이미 고쳐져 있음\n');
    else
        assert(count(code, old) == 1, 'WpManager 에서 "%s" 줄을 찾지 못했다', old);
        ch.Script = strrep(code, old, new);
        fprintf('  WpManager : 로이터 지점 여럿을 받게 고침\n');
    end

    %  로이터 지점의 도착 반경 — 'reached = d_next <= R;' 줄은 그대로 두고 그 뒤에 덧붙인다
    %  (patch_tp_obs 가 그 줄을 찾아 바꾸기 때문이다)
    code = ch.Script;
    if contains(code, 'loiter_R')
        fprintf('  WpManager : 로이터 도착 반경 이미 고쳐져 있음\n');
    else
        oldR = 'reached = d_next <= R;';
        assert(count(code, oldR) == 1, 'WpManager 에서 "%s" 줄을 찾지 못했다', oldR);
        ch.Script = strrep(code, oldR, [oldR newline ...
            'if any((k+1) == loiter_wp)       % 로이터 지점은 더 넓게 (patch_tp_loiter) — 일찍 돌기 시작한다' newline ...
            '    reached = d_next <= loiter_R;' newline ...
            'end']);
        d = Stateflow.Data(ch);  d.Name = 'loiter_R';  d.Scope = 'Parameter';
        fprintf('  WpManager : 로이터 지점 도착 반경 loiter_R\n');
    end

    % ---- LoiterVF ----
    ch = S.find('-isa','Stateflow.EMChart', '-regexp', 'Path', ['^' m '/.*LoiterVF$']);
    assert(numel(ch) == 1, 'LoiterVF 를 %d 개 찾았다 (1 개여야 한다)', numel(ch));
    code = ch.Script;
    if contains(code, 'patch_tp_loiter')
        fprintf('  LoiterVF  : 이미 고쳐져 있음\n');
    else
        old1 = ['dx = x_n - x_c;' newline 'dy = y_n - y_c;'];
        new1 = strjoin({
            '% 로이터 중심이 여럿이면 배에서 가장 가까운 것을 쓴다 (patch_tp_loiter)'
            '%   중심끼리 4 x 반경보다 떨어져 있어 도는 동안 다른 원으로 넘어가지 않는다'
            'dd = (x_n - x_c).^2 + (y_n - y_c).^2;'
            '[~, jc] = min(dd(:));'
            'xc = x_c(jc);  yc = y_c(jc);'
            'if numel(pc) > 1, pcj = pc(jc); else, pcj = pc(1); end'
            'dx = x_n - xc;'
            'dy = y_n - yc;'
            }, newline);
        old2 = 'chi_d  = theta + atan2(pc*r, -(r - rd));';
        new2 = 'chi_d  = theta + atan2(pcj*r, -(r - rd));';
        assert(count(code, old1) == 1, 'LoiterVF 에서 dx·dy 두 줄을 찾지 못했다');
        assert(count(code, old2) == 1, 'LoiterVF 에서 chi_d 줄을 찾지 못했다');
        code = strrep(code, old1, new1);
        code = strrep(code, old2, new2);
        ch.Script = code;
        fprintf('  LoiterVF  : 가장 가까운 중심 · 지점별 방향을 쓰게 고침\n');
    end

    if standalone
        save_system(m);
        close_system(m, 0);
        fprintf('  %s.slx 저장\n', m);
    end
end
