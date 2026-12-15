function [lat, lon] = tp_ned2ll(x_n, y_n, g0)
% TP_NED2LL  미션 좌표 (북 x_n, 동 y_n [m]) -> 위도·경도 [deg]  (WGS84, 국소 평면 근사)
%
%   g0 = [lat0 lon0 n0 e0]   미션 좌표 (n0, e0) 가 위경도 (lat0, lon0) 에 놓인다
%                            termproject_setup 17절 — 배 시작점 (start_north, start_east)
%   코스가 100 m 안팎이라 평면 근사 오차는 mm 수준이다 (Mapping Toolbox 불필요)

a  = 6378137.0;            % WGS84 장반경 [m]
e2 = 6.69437999014e-3;     % 이심률 제곱
p  = g0(1) * pi/180;
w  = sqrt(1 - e2*sin(p)^2);
Rm = a*(1 - e2) / w^3;     % 자오선 곡률반경 (남북)
Rn = a / w;                % 묘유선 곡률반경 (동서)

lat = g0(1) + (x_n - g0(3)) / Rm * 180/pi;
lon = g0(2) + (y_n - g0(4)) / (Rn*cos(p)) * 180/pi;
end
