function S = W08_dock_plot(out, ttl)
% W08_DOCK_PLOT  실습 E 의 결과를 그리고 상태별 · 접안 성능 지표를 낸다.
%
%   실습 A 의 W08_plot 과 **칸 배치가 같다** (2x3 + 추력 그림 하나).
%   달라진 곳만 적는다
%
%     궤적 칸     + ㄷ 자 도킹 스테이션 · 접근점 · 멈춘 자리의 선체 · ㄷ 자 확대 그림
%     상태 계단   눈금이 **넷**이 된다 (3 Dock 이 더해진다)
%     경로 오차   + 접안 구간의 선석까지 거리 (청록). 세 구간이 한 칸에서 읽힌다
%     추력 그림   + 선수추진기 F_B. 접안 구간에서 이것만 서는 것이 순수 옆걸음이다
%
%   왜 W08_plot 을 고쳐 쓰지 않는가
%     W08_plot 은 미션 상태를 셋으로 못박아 두었다 (ylim · yticks · yticklabels ·
%     i_fi 의 문턱 2.5). 넓히면 실습 A 의 그림이 같이 바뀌므로 사본을 둔다
%
%   반환값 S
%     S.t_loiter_in   로이터 진입 시각 [s]
%     S.t_loiter_out  로이터 종료 시각 [s]
%     S.t_dock_in     접안 시작 시각 [s]          (Dock 진입)
%     S.t_finish      임무 종료 시각 [s]          (접안 완료)
%     S.turns         로이터 회전수
%     S.mean_ye_wp    웨이포인트 구간 평균 |y_e| [m]
%     S.mean_re_lo    로이터 구간 평균 반경오차 [m]
%     S.berth_err     완료 문턱을 넘은 순간의 선석 위치 오차 [m]
%     S.berth_rest    멈춘 뒤(완료 +10 s)의 선석 위치 오차 [m]
%     S.coast         완료 뒤 미끄러진 거리 [m]
%     S.psi_hold      순수 옆걸음 구간의 최대 선수각 오차 [deg]
%     S.u_sway        순수 옆걸음 구간의 최대 |u| [m/s]   — 0 에 가까워야 한다
%     S.v_sway        순수 옆걸음 구간의 최대 |v| [m/s]
%     S.inside        **멈춘 뒤** 선체 네 점이 모두 베이 안에 있는가 (논리값)

if nargin < 2, ttl = ''; end

wpx = evalin('base','wp_north');
wpy = evalin('base','wp_east');
lxc = evalin('base','loiter_xc');
lyc = evalin('base','loiter_yc');
lrd = evalin('base','loiter_radius');

%  접안 묶음 — BerthRef 가 받는 dock_q 를 그대로 읽는다. 따로 적어 두면
%  설정을 고쳤을 때 그림과 제어가 조용히 어긋난다
q = evalin('base','dock_q');
dkx = q(1);  dky = q(2);  dpsi = q(3);
La  = q(4);  sd  = q(5);  Rd   = q(6);  Rs = q(7);
%  카메라가 베이를 골랐으면 (patch_tp_mission 의 BayPick) 그 베이의 동 좌표로 바꾼다.
%  BerthRef 가 실제로 받은 dock_q_sel 과 같은 값 — 마지막 샘플이 굳힌 베이다
try
    bl = out.tp_bay.Data;
    if ~isempty(bl), dky = bl(end); end
catch
end
apx = dkx - sd*La*sin(dpsi);          % 접근점 — BerthRef 의 식과 같아야 한다
apy = dky + sd*La*cos(dpsi);

t     = out.log_x_n.Time;
x_n   = out.log_x_n.Data;    y_n   = out.log_y_n.Data;
psi   = out.log_psi.Data;    pref  = out.log_psi_ref.Data;   %#ok<NASGU>
ye    = out.log_y_e.Data;    idx   = out.log_idx.Data;
mode  = out.log_mode.Data;   turns = out.log_turns.Data;
u     = out.log_u.Data;      v     = out.log_v.Data;
rlo   = out.log_r_lo.Data;   phase = out.log_phase.Data;
FL    = out.log_FL.Data;     FR    = out.log_FR.Data;
FB    = out.log_FB.Data;

i_wp = find(mode < 1.5);
i_lo = find(mode > 1.5 & mode < 2.5);
i_dk = find(mode > 2.5 & mode < 3.5);
i_fi = find(mode > 3.5 & mode < 4.5, 1);    % Finish 진입 = 접안 완료 (5 = Hold 는 빼고)
i_ho = find(mode > 4.5 & mode < 5.5);       % Hold — 웨이포인트 정지 유지 (patch_tp_mission)
i_be = find(mode > 6.5 & mode < 7.5);       % Berthed — 선석 정지 (patch_tp_mission)

if isempty(i_lo), S.t_loiter_in = NaN; S.t_loiter_out = NaN;
else,             S.t_loiter_in = t(i_lo(1)); S.t_loiter_out = t(i_lo(end)); end
if isempty(i_dk), S.t_dock_in = NaN;
else,             S.t_dock_in = t(i_dk(1)); end
if isempty(i_fi), S.t_finish = NaN; k_end = numel(t);
else,             S.t_finish = t(i_fi); k_end = i_fi; end

S.turns = max(turns);
S.mean_ye_wp = mean(abs(ye(i_wp(i_wp <= k_end))));
if isempty(i_lo)
    S.mean_re_lo = NaN;
else
    j = i_lo(max(1, round(0.3*numel(i_lo))):end);   % 진입 과도구간 제외 (표본이 적어도 0 번 인덱스가 되지 않게)
    S.mean_re_lo = mean(abs(rlo(j) - lrd));
end

% ---- 접안 지표 --------------------------------------------------------
%  구간을 반드시 밝힌다 — 순수 옆걸음은 phase 2 **한 구간**이다. 접안 전체로
%  평균을 내면 접근점에서 돌던 값이 섞여 들어가 선수각 유지가 실제보다 나빠 보인다
d_berth = hypot(x_n - dkx, y_n - dky);
%  접안 뒤 다시 나오는 임무(patch_tp_mission)에서는 Berthed(7) 의 처음이 "접안 완료",
%  끝이 "멈춘 뒤" 다. Berthed 가 없으면 옛 방식(Finish 진입 = 접안 완료)
if ~isempty(i_be), k_dock = i_be(1); else, k_dock = k_end; end
i_sw = find(phase > 1.5 & phase < 2.5);
i_sw = i_sw(i_sw <= k_dock);
S.berth_err = d_berth(k_dock);

%  멈춘 자리는 **두 번** 적는다 — 완료 문턱을 넘은 그 순간과, 옆걸음이 멎은 뒤.
%  완료 문턱(Rs)을 넘는 순간에도 배는 아직 옆으로 움직이고 있다. 위치제어가
%  오차를 지우며 세우는 데 시간이 걸리므로, 문턱 순간의 값만 적으면 실제로
%  멈춘 자리보다 좋게 보인다. 완료 +10 s 의 값도 함께 적는다
if ~isempty(i_be)
    k_rest = i_be(end);                 % 선석을 떠나기 직전
else
    k_rest = min(k_dock + round(10/(t(2) - t(1))), numel(t));
end
S.t_rest     = t(k_rest);
S.berth_rest = d_berth(k_rest);
S.coast      = hypot(x_n(k_rest) - x_n(k_dock), y_n(k_rest) - y_n(k_dock));
if isempty(i_sw)
    S.psi_hold = NaN;  S.u_sway = NaN;  S.v_sway = NaN;
else
    S.psi_hold = max(abs(ssa(psi(i_sw) - dpsi))) * 180/pi;
    S.u_sway   = max(abs(u(i_sw)));
    S.v_sway   = max(abs(v(i_sw)));
end

%  멈춘 자리가 ㄷ 안인가 — 중심 한 점이 아니라 **선체 네 점**으로 본다.
%  중심만 보면 선체가 벽에 박힌 채로도 합격이 된다
[qX, qY, inX, inY, pmX, pmY] = W08_dock_patch(dkx, dky, dpsi, sd);
[hXe, hYe] = hull_ned(x_n(k_rest), y_n(k_rest), psi(k_rest));
S.inside = all(inpolygon(hXe, hYe, inX, inY));

S.fig = figure('Name',['W08 실습 E  ' ttl], 'Position',[60 40 1240 820], 'Color','w');

% ---- 1. 궤적 (모드별 색) ----------------------------------------------
%  map_gcs = 1 (termproject_setup 17절) 이면 위성지도 (위도·경도 축) 위에 그린다
%  gplot · gtext · gpatch 가 미션 좌표 (동, 북) 를 받아 지도면 위경도로 바꿔 그린다
ax1 = subplot(2,3,[1 4]);
geo = false;
try, geo = evalin('base','map_gcs') ~= 0; catch, end
if geo
    g0 = [evalin('base','geo_lat0'), evalin('base','geo_lon0'), ...
          evalin('base','start_north'), evalin('base','start_east')];
    pos = get(ax1, 'Position');  delete(ax1);
    ax1 = geoaxes('Parent', S.fig, 'Position', pos);
    try
        geobasemap(ax1, evalin('base','map_basemap'));
    catch
        geobasemap(ax1, 'satellite');
    end
    setappdata(ax1, 'tp_g0', g0);
    hold(ax1, 'on');
    ax1.LatitudeLabel.String = '위도 [°]';  ax1.LongitudeLabel.String = '경도 [°]';
else
    hold(ax1, 'on'); grid(ax1, 'on'); axis(ax1, 'equal');
end
%  map_clean = 1 (17절) 이면 지도에 WP1~WP6 · 종료점과 항적만 남긴다 —
%  경로선·로이터 원·도킹 스테이션·노란 공·장애물 경유점·멈춘 자리 선체는 그리지 않는다
clean = false;
try, clean = geo && evalin('base','map_clean') ~= 0; catch, end
kWp = 1:numel(wpx);  k6 = numel(wpx);
if clean
    try, k6 = min(evalin('base','obs_leg0'), numel(wpx)); catch, end
    kWp = unique([1:k6, numel(wpx)]);            % WP1~WP6 + 종료점 (마지막 경유점)
end
th = linspace(0,2*pi,200);
hPlan = gobjects(0);
if ~clean
    hPlan = gplot(ax1, wpy, wpx, '--', 'Color',[0.4 0.4 0.4], 'LineWidth',1.2);
    for jl = 1:numel(lxc)       % 로이터 중심이 여럿일 수 있다
        gplot(ax1, lyc(jl) + lrd*cos(th), lxc(jl) + lrd*sin(th), '--', 'Color',[0.85 0.33 0.10], 'LineWidth',1.5);
    end
    gplot(ax1, lyc, lxc, 'p', 'MarkerEdgeColor',[0.85 0.33 0.10], ...
         'MarkerFaceColor',[1 0.85 0.2], 'MarkerSize',14);

    % ㄷ 자 도킹 스테이션 — 벽 세 면. 항적이 벽을 뚫었는지 눈으로 바로 걸린다
    gpatch(ax1, qY, qX, [0.82 0.76 0.66], [0.45 0.33 0.20], 1.1, 1);
    gplot(ax1, [apy pmY dky], [apx pmX dkx], '--', 'Color',[0.00 0.50 0.45], 'LineWidth',1.3);
    gplot(ax1, dky+Rs*cos(th), dkx+Rs*sin(th), ':', 'Color',[0.00 0.50 0.45]);
    gplot(ax1, dky, dkx, 's', 'MarkerEdgeColor',[0.00 0.50 0.45], ...
         'MarkerFaceColor','w', 'MarkerSize',11, 'LineWidth',1.6);
    gplot(ax1, apy, apx, 'o', 'MarkerEdgeColor',[0.00 0.50 0.00], ...
         'MarkerFaceColor','w', 'MarkerSize',9, 'LineWidth',1.6);
    gplot(ax1, apy+Rd*cos(th), apx+Rd*sin(th), ':', 'Color',[0.40 0.70 0.40]);

end

% 위성지도면 전 구간 항적을 밝은 실선으로 먼저 깐다 — 상태별 점은 접안까지만 찍히고
% 어두운 사진 위에서는 작은 점이 잘 안 보인다
if geo
    gplot(ax1, y_n, x_n, '-', 'Color',[0.20 0.90 1.00], 'LineWidth',2.0);
end

% 항적 — 상태별 색
k1 = i_wp(i_wp <= k_end);
gplot(ax1, y_n(k1), x_n(k1), '.', 'Color',[0 0.45 0.74], 'MarkerSize',4);
if ~isempty(i_lo), gplot(ax1, y_n(i_lo), x_n(i_lo), '.', 'Color',[0.95 0.45 0.20], 'MarkerSize',4); end
if ~isempty(i_dk), gplot(ax1, y_n(i_dk), x_n(i_dk), '.', 'Color',[0.05 0.58 0.53], 'MarkerSize',5); end

gplot(ax1, wpy(kWp), wpx(kWp), 's', 'MarkerEdgeColor',[0.75 0.1 0.1], ...
     'MarkerFaceColor','w', 'MarkerSize',10, 'LineWidth',1.6);
for i = kWp
    lab = sprintf('%d',i);
    if clean && i == numel(wpx) && i > k6, lab = '종료'; end
    gtext(ax1, wpy(i)+4, wpx(i)+5, lab, 'Color',[0.75 0.1 0.1], 'FontWeight','bold');
end
if ~clean && evalin('base','exist(''wp_buoy_n'',''var'')')          % 정지점 옆 노란 공 (13-b)
    gplot(ax1, evalin('base','wp_buoy_e'), evalin('base','wp_buoy_n'), 'o', 'MarkerEdgeColor',[0.6 0.5 0], ...
         'MarkerFaceColor',[1 0.85 0.1], 'MarkerSize',8);
end
if ~clean, gplot(ax1, y_n(1), x_n(1), 'go', 'MarkerFaceColor','g', 'MarkerSize',9); end

% 완료 뒤 미끄러진 토막 — 회색. 문턱을 넘은 자리와 멈춘 자리가 다르다
gplot(ax1, y_n(k_end:k_rest), x_n(k_end:k_rest), '.', 'Color',[0.55 0.55 0.55], 'MarkerSize',4);

% 멈춘 자리의 선체 — 베이 안에 들어갔는지 그림으로 보인다
if ~clean
    gpatch(ax1, hYe, hXe, [0.05 0.58 0.53], [0.15 0.15 0.15], 1.1, 0.85);
    gplot(ax1, y_n(k_end), x_n(k_end), 'ko', 'MarkerFaceColor','k', 'MarkerSize',7);
end
if geo                                       % 기록이 끝난 자리의 배 — 선체와 선수 방향
    kz = numel(x_n);
    [hXz, hYz] = hull_ned(x_n(kz), y_n(kz), psi(kz));
    gpatch(ax1, hYz, hXz, [1.00 0.30 0.30], [1 1 1], 1.2, 0.9);
    gplot(ax1, [y_n(kz) y_n(kz)+6*sin(psi(kz))], [x_n(kz) x_n(kz)+6*cos(psi(kz))], '-', ...
          'Color',[1 1 1], 'LineWidth',1.8);
end

if ~isempty(hPlan), try, uistack(hPlan, 'top'); catch, end, end                       % 계획선이 벽에 덮이지 않게
if ~geo, xlabel(ax1, 'y (동쪽) [m]'); ylabel(ax1, 'x (북쪽) [m]'); end
title(ax1, '궤적  (파랑 = 웨이포인트, 주황 = 로이터, 청록 = 접안)');

% ---- 1b. ㄷ 자 확대 — 멈춘 자리가 베이 안인지 그림만으로 읽힌다 --------
%  전체 궤적 칸에서 ㄷ 은 10 m 짜리라 점 하나로 보인다. 같은 칸의 빈 자리에
%  확대 그림을 겹쳐 둔다 (새 칸을 만들지 않는다 — 실습 A 와 칸 배치가 같아야 한다)
if ~clean                                    % map_clean 이면 확대 그림도 지도 위에 얹지 않는다
    pT  = get(ax1, 'Position');
    axZ = axes('Position', [pT(1)+0.010  pT(2)+0.012  pT(3)*0.46  pT(4)*0.30]);
    hold(axZ,'on'); grid(axZ,'on'); axis(axZ,'equal'); box(axZ,'on');
    patch('Parent',axZ, 'XData',qY, 'YData',qX, 'FaceColor',[0.82 0.76 0.66], ...
          'EdgeColor',[0.45 0.33 0.20], 'LineWidth',1.1);
    plot(axZ, dky+Rs*cos(th), dkx+Rs*sin(th), ':', 'Color',[0.00 0.50 0.45]);
    if ~isempty(i_dk)
        plot(axZ, y_n(i_dk), x_n(i_dk), '.', 'Color',[0.05 0.58 0.53], 'MarkerSize',5);
    end
    plot(axZ, y_n(k_end:k_rest), x_n(k_end:k_rest), '.', ...
         'Color',[0.55 0.55 0.55], 'MarkerSize',4);
    patch('Parent',axZ, 'XData',hYe, 'YData',hXe, 'FaceColor',[0.05 0.58 0.53], ...
          'FaceAlpha',0.85, 'EdgeColor',[0.15 0.15 0.15], 'LineWidth',1.1);
    plot(axZ, dky, dkx, 's', 'MarkerEdgeColor',[0.00 0.50 0.45], ...
         'MarkerFaceColor','w', 'MarkerSize',8, 'LineWidth',1.4);
    xlim(axZ, [min(qY)-2.5 max(qY)+4.5]);  ylim(axZ, [min(qX)-2.5 max(qX)+2.5]);
    set(axZ, 'FontSize',8, 'Color','w');
    title(axZ, sprintf('ㄷ 자 확대 — 멈춘 뒤 %.2f m', S.berth_rest), 'FontSize',8);
end

% ---- 2. 미션 상태 — 눈금이 넷이다 --------------------------------------
subplot(2,3,2);
stairs(t(1:k_end), mode(1:k_end), 'k', 'LineWidth',1.6); grid on;
ylim([0.5 7.5]); yticks(1:7);
yticklabels({'1 WP','2 Loiter','3 Dock','4 Finish','5 Hold','6 Undock','7 Berthed'});
xlabel('시간 [s]'); title('미션 상태');

% ---- 3. 웨이포인트 인덱스와 접안 단계 ----------------------------------
subplot(2,3,3); hold on; grid on;
stairs(t(1:k_end), idx(1:k_end), 'LineWidth',1.6);
stairs(t(1:k_end), phase(1:k_end), 'LineWidth',1.6, 'Color',[0.05 0.58 0.53]);
xlabel('시간 [s]'); ylabel('번호 / 단계');
legend({'leg 시작 인덱스','접안 단계 (0~3)'}, 'Location','northwest','FontSize',8);
title('웨이포인트 진행과 접안 단계');

% ---- 4. 오차 — 세 구간이 한 칸에 ---------------------------------------
subplot(2,3,5); hold on; grid on;
plot(t(k1), ye(k1), '.', 'Color',[0 0.45 0.74], 'MarkerSize',4);
if ~isempty(i_lo)
    plot(t(i_lo), rlo(i_lo)-lrd, '.', 'Color',[0.95 0.45 0.20], 'MarkerSize',4);
end
if ~isempty(i_dk)
    plot(t(i_dk), d_berth(i_dk), '.', 'Color',[0.05 0.58 0.53], 'MarkerSize',5);
end
yline(0,'k:');
yline(Rs, ':', 'Color',[0.05 0.58 0.53]);     % 접안 완료 문턱
xlabel('시간 [s]'); ylabel('오차 [m]');
legend({'y_e (WP)','r - r_d (로이터)','선석까지 거리 (접안)'}, ...
       'Location','best','FontSize',8);
%  한 줄로 쓰면 옆 칸 제목과 글자가 맞붙는다 — 두 줄로 끊는다
title({sprintf('경로 오차   WP %.2f m / 로이터 %.2f m', S.mean_ye_wp, S.mean_re_lo), ...
       sprintf('접안 %.2f m  (멈춘 뒤 %.2f m)', S.berth_err, S.berth_rest)});

% ---- 5. 속도 — 전후와 횡 ----------------------------------------------
%  실습 A 는 회전수와 u 를 겹쳐 놓았다. 실습 E 는 **횡 속도 v** 를 같이 본다 —
%  접안 구간에서 u 가 0 으로 내려앉고 v 만 서는 것이 순수 옆걸음의 증거다
subplot(2,3,6); hold on; grid on;
plot(t(1:k_end), u(1:k_end), 'LineWidth',1.4, 'Color',[0 0.45 0.74]);
plot(t(1:k_end), v(1:k_end), 'LineWidth',1.4, 'Color',[0.05 0.58 0.53]);
if ~isnan(S.t_dock_in), xline(S.t_dock_in, 'k--', '접안 시작'); end
xlabel('시간 [s]'); ylabel('속도 [m/s]');
legend({'u (전후)','v (횡)'}, 'Location','best','FontSize',8);
title(sprintf('속도   접안 구간 |u| %.3f / |v| %.3f m/s', S.u_sway, S.v_sway));

% ---- 추력 — 추진기 셋 --------------------------------------------------
figure('Name',['W08 실습 E 추진기  ' ttl], 'Position',[120 100 900 360], 'Color','w');
plot(t(1:k_end), FL(1:k_end), 'LineWidth',1.1); hold on;
plot(t(1:k_end), FR(1:k_end), 'LineWidth',1.1);
plot(t(1:k_end), FB(1:k_end), 'LineWidth',1.4, 'Color',[0.05 0.58 0.53]);
Fm = evalin('base','F_max');      yline(Fm,'r:');  yline(-Fm,'r:');
Fb = evalin('base','F_bow_max');  yline(Fb,':', 'Color',[0.05 0.58 0.53]);
yline(-Fb,':', 'Color',[0.05 0.58 0.53]);
if ~isnan(S.t_loiter_in),  xline(S.t_loiter_in, 'k--', '로이터 시작'); end
if ~isnan(S.t_loiter_out), xline(S.t_loiter_out,'k--', '로이터 종료'); end
if ~isnan(S.t_dock_in),    xline(S.t_dock_in,   'k--', '접안 시작'); end
grid on; xlabel('시간 [s]'); ylabel('추력 [N]');
legend({'F_L','F_R','F_B (선수)'}, 'Location','best','FontSize',8);
title('추력 — 접안 구간에서 F_B 가 선다');

% ---- 지표 -------------------------------------------------------------
fprintf('\n===== %s =====\n', ttl);
fprintf('  로이터 진입          %8.1f s\n', S.t_loiter_in);
fprintf('  로이터 종료          %8.1f s   (%.2f 바퀴)\n', S.t_loiter_out, S.turns);
if ~isempty(i_ho)
    fprintf('  정지 유지 (Hold)     %8.1f ~ %.1f s   (%.1f s)\n', t(i_ho(1)), t(i_ho(end)), t(i_ho(end)) - t(i_ho(1)));
end
if isnan(S.t_dock_in)
    fprintf('  접안 시작                미진입\n');
else
    fprintf('  접안 시작            %8.1f s\n', S.t_dock_in);
end
if isnan(S.t_finish)
    fprintf('  접안 완료                미완료\n');
else
    fprintf('  접안 완료            %8.1f s   (접안에 %.1f s)\n', ...
            S.t_finish, S.t_finish - S.t_dock_in);
end
fprintf('  WP 구간 평균 |y_e|   %8.3f m\n', S.mean_ye_wp);
fprintf('  로이터 평균 반경오차 %8.3f m\n', S.mean_re_lo);
fprintf('  선석 위치 오차       %8.3f m   (완료 문턱 %.2f m 을 넘은 순간)\n', ...
        S.berth_err, Rs);
fprintf('  멈춘 뒤 위치 오차    %8.3f m   (완료 +10 s, 그 사이 %.2f m 미끄러짐)\n', ...
        S.berth_rest, S.coast);
fprintf('  옆걸음 선수각 오차   %8.3f deg  (최대, phase 2 전 구간)\n', S.psi_hold);
fprintf('  옆걸음 |u| / |v|     %8.3f / %.3f m/s  (최대, phase 2 전 구간)\n', ...
        S.u_sway, S.v_sway);
if S.inside
    fprintf('  선체 네 점           멈춘 뒤 모두 ㄷ 안\n');
else
    fprintf('  선체 네 점           ** ㄷ 밖으로 나감 **\n');
end

end

% ---- 선체 다각형 (실시간 화면과 같은 모양, 실척) -------------------------
function [X, Y] = hull_ned(x, y, psi)
L = 2.45;  B = 1.03;                           % 반길이 · 반폭 [m]
bx = L * [ -1   -1    0.5   1    0.5 ];
by = B * [  1   -1   -1     0    1   ];
c = cos(psi);  s = sin(psi);
X = x + bx*c - by*s;
Y = y + bx*s + by*c;
end

% ---- ssa : 최단 부호각 ---------------------------------------------------
function a = ssa(a)
a = atan2(sin(a), cos(a));
end

% =====================================================================
% 궤적 칸 그리기 — 미션 좌표 (동 E, 북 N) 를 받는다 (W08_dock_animate 와 같은 규칙)
%   축에 tp_g0 가 있으면 위성지도 — tp_ned2ll 로 위경도로 바꿔 geoplot
%   geoaxes 에는 patch 가 없다 — 다각형은 닫힌 굵은 선으로 그린다
% =====================================================================
function h = gplot(ax, E, N, varargin)
g0 = getappdata(ax, 'tp_g0');
if isempty(g0)
    h = plot(ax, E, N, varargin{:});
else
    [la, lo] = tp_ned2ll(N, E, g0);
    h = geoplot(ax, la, lo, varargin{:});
end
end

function h = gtext(ax, E, N, str, varargin)
g0 = getappdata(ax, 'tp_g0');
if isempty(g0)
    h = text(ax, E, N, str, varargin{:});
else
    [la, lo] = tp_ned2ll(N, E, g0);
    h = text(ax, la, lo, str, varargin{:});
end
end

function h = gpatch(ax, E, N, face, edge, lw, alpha)
g0 = getappdata(ax, 'tp_g0');
if isempty(g0)
    h = patch('Parent',ax, 'XData',E, 'YData',N, 'FaceColor',face, ...
              'FaceAlpha',alpha, 'EdgeColor',edge, 'LineWidth',lw);
else
    E = E(:).';  N = N(:).';
    E(end+1) = E(1);  N(end+1) = N(1);                    % 닫는다
    [la, lo] = tp_ned2ll(N, E, g0);
    h = geoplot(ax, la, lo, '-', 'Color',face, 'LineWidth',3);
end
end
