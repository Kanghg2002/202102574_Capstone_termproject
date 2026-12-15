
clear; clc;

set(groot, 'defaultAxesFontName',   '맑은 고딕');
set(groot, 'defaultTextFontName',   '맑은 고딕');
set(groot, 'defaultLegendFontName', '맑은 고딕');

%% ====================================================================
%  1. 웨이포인트 경로
wp_north = [ -32   10   26   22   6   -14 ];
wp_east  = [   0    -2   -31   -57   -42   -22 ];


obs_on    = 1;          % 0 이면 붙이지 않는다 — 마지막 웨이포인트에서 끝
obs_north = [-15.2 -18.1 -21.4 -33.9 -37.2 -36.3 -33.7 -19.2 -17.0 -17.2 -20.8 -35.2 -38.7 -39.0];
obs_east  = [-30.7 -37.6 -39.2 -39.4 -43.7 -47.1 -49.0 -49.9 -52.8 -56.3 -59.1 -60.1 -68.1 -73.4];
obs_leg0  = numel(wp_north);       % 이 구간부터 장애물 구간 (마지막 WP -> 첫 경유점)
if obs_on
    wp_north = [wp_north obs_north];
    wp_east  = [wp_east  obs_east];
end

Delta = 10;     % LOS lookahead distance [m]
R_LOS = 5;      % 웨이포인트 수락반경 [m]

%% ====================================================================
%  2. 로이터링 

loiter_wp     = [3, 4, 5];
loiter_radius = 5;                         % 모든 지점 공통 [m]
loiter_turns  = 1;                         % 지점마다 바퀴 수
loiter_R      = 8;                        % 로이터 지점 도착 판정 반경 [m] — R_LOS(5) 보다 넓게, 일찍 돌기 시작
                                           %   5 이면 원 위에서 중심을 향한 채 시작해 1.7~11.1 m 를 오감,
                                           %   10 이면 5.2~10.0 m (파이썬 모의시험). 12 로 늘려도 더 빨라지지 않음
p_c           = [0.313, 0.313, -0.313];    % 지점마다 (loiter_wp 와 같은 순서)

u_ref = 1.5;             % 목표 속도 [m/s] — WpFollow · Loiter 공통

%% ====================================================================
%  3. 제어 게인

% =====================================================================
Kp_psi = 400;   Kd_psi = 200;      % 선수각 P–D  (마이너스는 SumN 의 '+-' 에 있다)
Kp_u   = 300;   Ki_u   = 100;      % 서지 PI

Kp_x = 0.4;     Kp_y = 0.4;        % 위치 P (외부루프) [ (m/s) / m ]
u_max = 1.5;    v_max = 0.6;       % 외부루프 속도 지령 포화 [m/s]
Kp_v = 300;     Ki_v = 100;        % 스웨이 PI
Kb   = Ki_u / Kp_u;                % 역산 안티와인드업 계수 (6주차와 같다)

half_beam = 1.027135;              % 좌우 추진기 간 반폭 [m]
F_max     = 500;                   % 좌·우 추진기 한계 [N]
l_bow     = 0.75;                  % 선수추진기의 선체중심 앞쪽 거리 [m]
F_bow_max = 250;                   % 선수추진기 한계 [N]
bow_on    = 1;                     % 0 으로 두면 선수추진기를 끈다 (비교 실험용)

%% ====================================================================
%  4. 운동모델 계수
% =====================================================================
m_usv = 211;    Izz = 653;
Xu = 100;  Xuu = 150;
Yv = 100;  Yvv = 100;
Nr = 800;  Nrr = 800;

%% ====================================================================
%  5. 추진기 모델 
% =====================================================================
k_prop    = 1000 * 0.004422 * 0.2^4;
n_max     = sqrt(F_max / k_prop);
n_bow_max = sqrt(F_bow_max / k_prop);
tau_n     = 0.30;

%% ====================================================================
%  6. 도킹

% =====================================================================
dock_north =  26.0;    % 접안 완료 위치 — 파랑 네모 베이 한가운데 [m, NED]
dock_east  =  -8.6;
dock_deg   = -90;      % 접안 자세 — 선수각 [deg]. 서쪽을 보고 가로로 선다
berth_side =  -1;      % 접근점이 남쪽에 오도록 (위 공식)
L_app      =   8;      % 접근점을 접안점 남쪽 몇 m 에 둘 것인가 [m] — 접근점 (18, -8.6)

R_dock = 4;            % 접근점 도달 판정 반경 [m] — 이 안이면 선수각 맞추기로
R_stop = 1.5;          % 접안 완료 판정 반경 [m] — 이탈 완료 판정에도 쓴다 (접근점 1.5 m 안)
dock_dwell = 5;        % 선석에서 멈춰 있을 시간 [s] — 반경 hold_radius · 속력 hold_vmax 기준

%% ====================================================================
%  7. 실시간 그림
% =====================================================================
animate       = 1;
animate_every = 1;
boat_scale    = 2;

%% ====================================================================
%  8. VRX 스폰 위치
% =====================================================================
%  출발점 — 미션 좌표계(웨이포인트를 적은 좌표계)에서 배가 출발하는 위치 [m]
start_north = -32;
start_east  =   0;

%  VRX 스폰 위치 — Gazebo 월드 좌표 (ENU y, ENU x) [m]. 설치마다 다르다.
%  ground truth 첫 샘플로 확인해 고칠 것 (아래 값은 W08_dock_setup 의 기본값)
spawn_north =  -32;
spawn_east  = 0;

%  원점 = 스폰 - 출발점  →  Nav 의 x_n = ey - origin_north 가 스폰에서 start_north 가 된다
origin_north = spawn_north - start_north;
origin_east  = spawn_east  - start_east;

%% ====================================================================
%  9. 자동 계산 
% =====================================================================
Ts_ctrl = 0.05;

n_wp = numel(wp_north);
if any(loiter_wp < 2) || any(loiter_wp > n_wp - 1) || any(loiter_wp ~= round(loiter_wp))
    error('loiter_wp 는 2 이상 %d 이하의 정수여야 합니다 (마지막 웨이포인트 제외).', n_wp - 1);
end
if numel(p_c) ~= 1 && numel(p_c) ~= numel(loiter_wp)
    error('p_c 는 숫자 하나이거나 loiter_wp 와 같은 개수(%d)여야 합니다.', numel(loiter_wp));
end
if numel(p_c) == 1, p_c = repmat(p_c, 1, numel(loiter_wp)); end

loiter_xc = wp_north(loiter_wp);       % 행벡터 — 지점마다 하나
loiter_yc = wp_east(loiter_wp);


if loiter_R < R_LOS || loiter_R < loiter_radius
    error('loiter_R (%g) 는 R_LOS (%g) 와 loiter_radius (%g) 이상이어야 합니다.', loiter_R, R_LOS, loiter_radius);
end
for i = 1:numel(loiter_wp)
    k_lo = loiter_wp(i);
    d_prev = hypot(wp_north(k_lo) - wp_north(k_lo-1), wp_east(k_lo) - wp_east(k_lo-1));
    if d_prev <= loiter_R + 1
        error('WP%d 가 앞 웨이포인트에서 %.1f m — loiter_R (%g m) 보다 멀어야 합니다.', k_lo, d_prev, loiter_R);
    end
end
for i = 1:numel(loiter_wp)
    for j = i+1:numel(loiter_wp)
        d_lo = hypot(loiter_xc(i) - loiter_xc(j), loiter_yc(i) - loiter_yc(j));
        if d_lo < 4*loiter_radius
            error('로이터 중심 WP%d · WP%d 사이가 %.1f m — 4 x 반경(%g m) 보다 멀어야 합니다.', ...
                  loiter_wp(i), loiter_wp(j), d_lo, 4*loiter_radius);
        end
    end
end

%  추력배분 계수 묶음 — Alloc 블록이 이 벡터 하나를 받는다 (6주차와 같은 순서)
alloc_prm = [half_beam; l_bow; F_max; F_bow_max];

%  도킹 설정 묶음 — BerthRef 블록이 이 벡터 하나를 받는다
dock_q = [dock_north; dock_east; dock_deg*pi/180; L_app; berth_side; R_dock; R_stop];

%  접근점 — BerthRef 안에서 다시 계산하지만, 그림과 점검에 쓰려고 여기서도 낸다
app_north = dock_north - berth_side * L_app * sin(dock_deg*pi/180);
app_east  = dock_east  + berth_side * L_app * cos(dock_deg*pi/180);

%  초기 선수각 — 출발점과 겹치지 않는 첫 웨이포인트를 향한다 (WP(1) 이 출발점이므로)
k_first  = find(hypot(wp_north - start_north, wp_east - start_east) > 1, 1);
psi_init = atan2(wp_east(k_first) - start_east, wp_north(k_first) - start_north);
x0 = [0.1; 0; 0; start_north; start_east; psi_init];   % [u v r N E psi]


fprintf('W08 실습 E 설정 완료\n');
fprintf('  출발점 (x,y) = (%g, %g),  초기 선수각 %.1f°\n', start_north, start_east, psi_init*180/pi);
fprintf('  VRX 원점 = 스폰 (%g, %g) - 출발점 = (%g, %g)\n', spawn_north, spawn_east, origin_north, origin_east);
fprintf('  웨이포인트 %d개\n', n_wp);
for i = 1:numel(loiter_wp)
    if p_c(i) > 0, dir_name = '시계방향(우현)'; else, dir_name = '반시계방향(좌현)'; end
    fprintf('  WP%d (%g, %g) 도착 시 로이터링 — 반경 %g m, %g 바퀴, %s\n', ...
            loiter_wp(i), loiter_xc(i), loiter_yc(i), loiter_radius, loiter_turns, dir_name);
end
fprintf('  접안 위치 (x,y) = (%g, %g),  자세 %g°,  접근점 (%.1f, %.1f)\n', ...
        dock_north, dock_east, dock_deg, app_north, app_east);
fprintf('  목표 속도 %g m/s, 접안 옆걸음 한계 %g m/s\n', u_ref, v_max);

%% ====================================================================
%  11. 장애물회피 

% =====================================================================
oa_on      = 1;              % 0 이면 회피를 끈다 (비교 실험용)
oa_timeout = 0.5;            % /vfh/command 가 이 시간 [s] 넘게 끊기면 원래 지령으로
oa_legs    = [2, n_wp-1];    % 회피를 허용할 구간 [처음, 끝]. 구간 1 (게이트) 은 뺀다 —
                             % 회피기가 게이트 부표를 장애물로 보고 밀어낸다

if oa_on
    fprintf('  장애물회피 켬 — 구간 %d~%d, WpFollow 에서만, 끊김 %.2f s 면 해제\n', ...
            oa_legs(1), oa_legs(2), oa_timeout);
else
    fprintf('  장애물회피 끔 (oa_on = 0)\n');
end

%% ====================================================================
%  12. 항로추종

% =====================================================================
gate_on      = 1;            % 0 이면 카메라를 쓰지 않고 LOS 만 쓴다 (비교 실험용)
gate_timeout = 0.5;          % /gate/command 가 이 시간 [s] 넘게 끊기면 LOS 로
gate_legs    = [1, 1];       % 카메라 유도를 쓸 구간 — 구간 1 = 출발점 -> WP1

if gate_on
    fprintf('  항로추종(카메라) 켬 — 구간 %d~%d, 끊김 %.2f s 면 LOS\n', ...
            gate_legs(1), gate_legs(2), gate_timeout);
else
    fprintf('  항로추종(카메라) 끔 (gate_on = 0) — LOS 만\n');
end

%% ====================================================================
%  13. 위치유지 — hold_wp 의 점마다 멈춰 hold_time 초 버틴 뒤 다음으로 (patch_tp_mission)

% =====================================================================
hold_wp      = [2, obs_leg0];   % (10, 0) · (-14, -20) — 웨이포인트 번호
hold_to_dock = [1, 0];
%  멈춘 채 겨눌 점 — 도킹으로 이어지지 않는 지점(hold_to_dock 0)에서 선수를 이 점으로 돌린 뒤 출발한다
%    WP6 → 장애물 진입 게이트 빨강(동 -30, 북 -10) · 초록(동 -30, 북 -20) 의 가운데 = (북 -15, 동 -30)
%    NaN 이면 다음 웨이포인트를 겨눈다.  도킹 앞 지점은 쓰지 않는다 (도크 가운데를 봄, 14절)
hold_aim_n   = [NaN, -15];
hold_aim_e   = [NaN, -30];
%  순서 — ① 정지·대기 hold_time 초 (반경·속력만 봄)  ② 재정렬: 지금 자리에서 겨냥점을 다시 계산해
%         선수를 ±hold_aim_tol° 로 맞추고 hold_aim_settle 초 버팀  ③ 출발
hold_aim_tol    = 3;       % 재정렬 — 겨냥 방향에서 이 안이면 맞은 것 [deg]
hold_aim_settle = 1.0;     % 재정렬 — 이 시간 [s] 연속 맞아야 출발 (지나치며 스친 것은 안 침)
hold_aim_wait   = 30;      % Hold 에 들어온 뒤 이 시간 [s] 이 지나면 정렬이 안 돼도 출발 (멈춰 버리지 않게)
hold_time    = [5, 5];   % 버틸 시간 [s] — 점마다 (WP2 · WP6). WP6 은 반으로 줄임
                           %   요구조건 3-2 의 판정은 "정지 후 5 초" 다 — 2.5 초면 구간 5 위치유지 점수를 잃을 수 있음
hold_radius  = 1.0;        % 정지 판정 반경 [m] — 정지점(부표 옆, 13-b) 둘레. 부표까지 hold_standoff + 이것 <= 4.8 m
hold_vmax    = 0.2;        % 정지 판정 속력 [m/s]

if isscalar(hold_time), hold_time = repmat(hold_time, 1, numel(hold_wp)); end
if ~obs_on                 % 장애물 경유점을 안 붙였으면 WP6 이 마지막 — 위치유지 대신 Finish 가 지킨다
    keep = hold_wp <= n_wp - 1;
    hold_wp = hold_wp(keep);  hold_to_dock = hold_to_dock(keep);
    hold_aim_n = hold_aim_n(keep);  hold_aim_e = hold_aim_e(keep);  hold_time = hold_time(keep);
end
if any(hold_wp < 2) || any(hold_wp > n_wp - 1) || any(ismember(hold_wp, loiter_wp)) || numel(unique(hold_wp)) < numel(hold_wp)
    error('hold_wp 는 2~%d 의 서로 다른 번호이고 로이터 지점(%s)과 겹치지 않아야 합니다.', n_wp - 1, mat2str(loiter_wp));
end
if numel(hold_time) ~= numel(hold_wp)
    error('hold_time 은 숫자 하나이거나 hold_wp 와 개수가 같아야 합니다.');
end
if numel(hold_aim_n) ~= numel(hold_wp) || numel(hold_aim_e) ~= numel(hold_wp)
    error('hold_aim_n · hold_aim_e 는 hold_wp 와 개수가 같아야 합니다 (안 쓰면 NaN).');
end
if hold_aim_wait <= max(hold_time) + hold_aim_settle
    error('hold_aim_wait (%g s) 는 hold_time + hold_aim_settle 보다 길어야 합니다.', hold_aim_wait);
end
if numel(hold_to_dock) ~= numel(hold_wp) || sum(hold_to_dock) > 1
    error('hold_to_dock 은 hold_wp 와 개수가 같고, 1 은 하나뿐이어야 합니다 (도킹은 한 번).');
end
nh = numel(hold_wp);
hold_q = [wp_north(hold_wp); wp_east(hold_wp); hold_time(:).'; repmat(hold_radius, 1, nh); ...
          repmat(hold_vmax, 1, nh); repmat(R_LOS, 1, nh); hold_wp; hold_to_dock];
aim_n = hold_aim_n;  aim_e = hold_aim_e;
nx = isnan(aim_n) | isnan(aim_e);
aim_n(nx) = wp_north(hold_wp(nx) + 1);  aim_e(nx) = wp_east(hold_wp(nx) + 1);   % 없으면 다음 웨이포인트
hold_q = [hold_q; aim_n; aim_e; repmat(hold_aim_tol*pi/180, 1, nh); repmat(hold_aim_wait, 1, nh); repmat(hold_aim_settle, 1, nh)];
for j = 1:nh
    if hold_to_dock(j), nxt = '도킹'; else, nxt = sprintf('대기 뒤 (%g, %g) 로 ±%g° 재정렬 %g 초 → 출발', aim_n(j), aim_e(j), hold_aim_tol, hold_aim_settle); end
    fprintf('  WP%d (%g, %g) 도착 시 정지 — 반경 %g m · 속력 %g m/s 이하로 %g 초 → %s\n', ...
            hold_wp(j), hold_q(1,j), hold_q(2,j), hold_radius, hold_vmax, hold_time(j), nxt);
end

%% ====================================================================
%  14. 베이 고르기 — 카메라(TP_vrx_lite/bay_picker.py)

% =====================================================================
bay_on      = 1;                  % 0 이면 카메라를 안 보고 dock_east 로 간다
bay_east    = [-8.6 0 8.6];       % 베이 중심 동 (미션 좌표) [m] — 요구조건 3-3
bay_look    = 26.15;              % 위치유지 중 바라볼 북 좌표 — 베이 가운데 (입구 22.5 ~ 뒷벽 29.8)
bay_wait    = 20;                 % 위치유지에서 베이 결정을 기다릴 최대 시간 [s]
bay_timeout = 1.0;                % /dock/bay 가 이보다 오래 안 오면 무시 [s]

if min(abs(bay_east - dock_east)) > 0.01
    error('dock_east (%g) 가 bay_east %s 중 하나여야 합니다 (기본 베이).', dock_east, mat2str(bay_east));
end
if bay_on
    fprintf('  베이 고르기(카메라) 켬 — 베이 동 %s, 못 고르면 %g 초 뒤 기본 베이 동 %g\n', ...
            mat2str(bay_east), bay_wait, dock_east);
else
    fprintf('  베이 고르기 끔 (bay_on = 0) — 동 %g 베이로\n', dock_east);
end

%% ====================================================================
%  13-b. 정지점을 부표 옆으로 — 웨이포인트에 떠 있는 노란 공에 걸리지 않게
%
% =====================================================================
hold_standoff = 3.8;          % 정지점 — 부표에서 [m]. 0 이면 옛 동작(부표 위)
%  노란 공 실제 좌표 — TP_haeyang/haeyangnuri.sdf 의 wp1_buoy (동 0, 북 10) · wp2_buoy (동 -20, 북 -14)
%  (반지름 0.5 m). **웨이포인트(1절)와 다르다** — WP2 (10,-2) · WP6 (-14,-24) 는 공에서 2 · 4 m 비켜 있다.
%  공을 웨이포인트로 잘못 잡으면 정지점이 진짜 공에서 2.1 m 에 놓여 선체가 공에 걸렸다 (파이썬 모의 -0.49 m)
hold_buoy_n   = [ 10  -14];   % 노란 공 북 [m] (hold_wp 순서). NaN = 웨이포인트 좌표
hold_buoy_e   = [  0  -20];   % 노란 공 동 [m]
%  정지점으로 들어오는 출발 자리 — NaN 이면 앞 웨이포인트.
%  WP2 는 WP1(-32,0) 이 아니라 카메라 항로추종이 끝나는 마지막 게이트 가운데 (북 1.5, 동 -2.6) 에서 들어온다
hold_from_n   = [ 1.5  NaN];
hold_from_e   = [-2.6  NaN];
hold_near_n   = [-10 -20];    % 같이 피할 근처 공 [m] — 장애물 진입 게이트 빨강·초록 (12절 설명)
hold_near_e   = [-30 -30];

if hold_standoff + hold_radius > 4.8
    error('hold_standoff (%g) + hold_radius (%g) 가 4.8 m 를 넘으면 부표 5 m 판정을 벗어날 수 있습니다.', hold_standoff, hold_radius);
end
if numel(hold_buoy_n) > nh      % obs_on = 0 이면 hold_wp 가 하나로 줄었다 — 앞의 것만 쓴다
    hold_buoy_n = hold_buoy_n(1:nh);  hold_buoy_e = hold_buoy_e(1:nh);
    hold_from_n = hold_from_n(1:nh);  hold_from_e = hold_from_e(1:nh);
end
if any([numel(hold_buoy_n) numel(hold_buoy_e) numel(hold_from_n) numel(hold_from_e)] ~= numel(hold_wp))
    error('hold_buoy_n/e · hold_from_n/e 는 hold_wp 와 같은 개수 (%d) 여야 합니다.', numel(hold_wp));
end
seg_d = @(p, a, b) norm(p - (a + max(0, min(1, dot(p - a, b - a) / max(dot(b - a, b - a), eps))) * (b - a)));
wp_buoy_n = nan(1, nh);  wp_buoy_e = nan(1, nh);     % 그림용 — 공 자리
for j = 1:nh
    k_h  = hold_wp(j);
    bq = [wp_north(k_h); wp_east(k_h)];
    if ~isnan(hold_buoy_n(j)), bq(1) = hold_buoy_n(j); end
    if ~isnan(hold_buoy_e(j)), bq(2) = hold_buoy_e(j); end
    wp_buoy_n(j) = bq(1);  wp_buoy_e(j) = bq(2);
    pv = [wp_north(k_h - 1); wp_east(k_h - 1)];
    if ~isnan(hold_from_n(j)), pv = [hold_from_n(j); hold_from_e(j)]; end   % 실제로 들어오는 자리
    if hold_to_dock(j)
        nx = [repmat(app_north, 1, numel(bay_east)); bay_east + berth_side*L_app*cos(dock_deg*pi/180)];
    else
        nx = [aim_n(j); aim_e(j)];
    end
    P = bq;
    if hold_standoff > 0
        best = -inf;
        for deg = 0:5:355
            Pc  = bq + hold_standoff * [cosd(deg); sind(deg)];
            clr = inf;
            for o = [bq, [hold_near_n; hold_near_e]]          % 노란 공 + 근처 공
                clr = min(clr, seg_d(o, pv, Pc));
                for i = 1:size(nx, 2), clr = min(clr, seg_d(o, Pc, nx(:, i))); end
            end
            cost  = norm(Pc - pv) + mean(vecnorm(nx - Pc));
            score = min(clr, 3.0) * 1000 - cost;
            if score > best, best = score;  P = Pc;  c_best = clr; end
        end
        fprintf('  WP%d — 노란 공 (%g, %g) 옆 %.1f m 인 (%.1f, %.1f) 로 옮김. 오가는 길이 공들에서 %.2f m\n', ...
                k_h, bq(1), bq(2), hold_standoff, P(1), P(2), c_best);
    end
    wp_north(k_h) = P(1);  wp_east(k_h) = P(2);   % LOS·위치유지·출발 모두 이 점을 쓴다
    hold_q(1:2, j) = P;
end

%% ====================================================================
%  15. 장애물 구간 

% =====================================================================
Delta_obs   = 4;          % 장애물 구간 LOS 전방거리 [m]
R_obs       = 3;          % 장애물 구간 수락반경 [m]
u_obs       = 0.8;        % 장애물 구간 속력 [m/s] — 1.0 이면 선회율 10 °/s 에서 여유 0.6 m, 0.8 이면 2.0 m 이상
finish_stop = 10;         % Finish 뒤 이 시간 [s] 이 지나면 시뮬레이션을 멈춘다 (0 이면 계속)

if ~obs_on, obs_leg0 = n_wp + 1; end          % 붙이지 않았으면 어느 구간도 해당 없음
if obs_on && any(abs([origin_north origin_east]) > 0.01)
    warning('장애물 경유점은 월드 좌표다. 원점이 (%g, %g) 이므로 그만큼 빼야 한다.', origin_north, origin_east);
end
obs_q = [obs_leg0; Delta_obs; R_obs; u_obs; finish_stop];
if obs_on
    fprintf('  장애물 구간 — 구간 %d~%d (경유점 %d 개), Delta %g · R %g · %g m/s, 종료 게이트 뒤 %g s 에 정지\n', ...
            obs_leg0, n_wp - 1, numel(obs_north), Delta_obs, R_obs, u_obs, finish_stop);
end

%% ====================================================================
%  16. 위성지도 (GCS 화면)

% =====================================================================
map_gcs     = 1;                     % 1 = 위성지도,  0 = 예전 평면 (y 동 · x 북 [m])
geo_lat0    = 35.18591280824009;     % 배 시작점 위도 [°]
geo_lon0    = 128.56658688266998;    % 배 시작점 경도 [°]
map_basemap = 'satellite';           % 'satellite' · 'streets' · 'topographic' · 'none' ...
map_clean   = 1;                     % 1 = 지도에 WP1~WP6 · 종료점만 (경로선·반경 원·도킹 스테이션·노란 공·장애물 경유점 숨김)
if map_gcs
    [la_tmp, lo_tmp] = tp_ned2ll(wp_north, wp_east, [geo_lat0 geo_lon0 start_north start_east]);
    fprintf('  위성지도 — 시작점 (%.6f, %.6f).  WP2 (%.6f, %.6f)\n', geo_lat0, geo_lon0, la_tmp(2), lo_tmp(2));
    clear la_tmp lo_tmp
end

%% ====================================================================

% =====================================================================
auto_run = 0;

skip_run = getappdata(0, 'W08_dock_skip_run');
if isempty(skip_run), skip_run = false; end
setappdata(0, 'W08_dock_skip_run', false);

%% ====================================================================
%  ROS 2 도메인 — WSL 의 ~/.bashrc 와 같아야 토픽이 보인다
% =====================================================================
ros_domain_id = '7';
setenv('ROS_DOMAIN_ID', ros_domain_id);
fprintf('  ROS_DOMAIN_ID = %s  (WSL 의 echo $ROS_DOMAIN_ID 와 같아야 함)\n', ros_domain_id);

if auto_run && ~skip_run
    fprintf('\n오프라인 모델 실행 중  (auto_run = 0 으로 두면 실행하지 않는다)\n');
    load_system('W08_2_dock');
    out = sim('W08_2_dock');
    W08_dock_plot(out, sprintf('WP -> 로이터(WP%s, %g바퀴씩) -> WP -> 접안', ...
                               mat2str(loiter_wp), loiter_turns));
end
