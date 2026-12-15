# 텀프로젝트 — 무인수상선 자율 임무 (해양누리공원 월드)

WAM-V 가 가제보(VRX)의 해양누리공원 월드에서 임무 전 구간을 **자율로** 수행한다.
제어·임무 판단은 MATLAB/Simulink(`termproject.slx`)가, 인지(카메라·라이다)는 WSL 의 ROS 2 노드가 맡는다.

```
출발 → 게이트 통과(카메라) → WP2 위치유지 → 도킹(카메라로 베이 선택, 옆걸음 접안·이탈)
     → 로이터링(WP3·4·5) → WP6 위치유지 → 장애물 구간(라이다 회피) → 종료 게이트 뒤 정지
```

\---

## 1\. 폴더 구조

이 폴더 안의 것만으로 돈다

|폴더|무엇|어디서 실행|
|-|-|-|
|`termproject/`|Simulink 모델 · 설정 · GCS 화면 · 결과 그림 · 녹화 영상 합치기|Windows MATLAB|
|`TP\\\_haeyang/`|해양누리공원 월드 띄우기 · 보기 카메라 · 가제보 화면 녹화|WSL|
|`TP\\\_vrx\\\_lite/`|배 URDF 만들기 · 카메라 인지 노드(게이트·베이) · 확인 도구 · VRX 끄기|WSL|
|`lidar/`|라이다 충돌회피 노드 (`vfh\\\_avoider` 등)|WSL|

주요 파일

|파일|하는 일|
|-|-|
|`termproject/termproject.slx`|본 모델 (임무 상태기계 · LOS · 로이터 · 위치제어 · 도킹)|
|`termproject/termproject\\\_setup.m`|**모든 설정값** — 웨이포인트, 게인, 도킹, 위치유지, 회피 등|
|`termproject/W08\\\_dock\\\_animate.m`|실시간 GCS 화면 (위성지도 · 상태 타임라인). 녹화 기능 포함|
|`termproject/W08\\\_dock\\\_plot.m`|실행이 끝나면 결과 그림과 지표|
|`termproject/build\\\_tp\\\_avoid.m`|`termproject.slx` → `termproject\\\_oa.slx` 다시 만들기 (아래 6장)|
|`termproject/TP\\\_make\\\_video.m`|가제보 · GCS 프레임을 나란히 붙여 mp4 로|
|`TP\\\_haeyang/run\\\_haeyang.sh`|월드 + 배 띄우기|
|`TP\\\_haeyang/rec\\\_gazebo.py`|가제보 창을 일정 간격으로 저장 + 접촉 기록|
|`TP\\\_vrx\\\_lite/gate\\\_follower.py`|카메라 → 게이트 가운데 방위 (`/gate/command`)|
|`TP\\\_vrx\\\_lite/bay\\\_picker.py`|카메라 → 들어갈 베이 (`/dock/bay`)|
|`lidar/run\\\_ca\\\_nodes.sh`|라이다 → 회피 방위 (`/vfh/command`)|
|`TP\\\_vrx\\\_lite/stop\\\_vrx.sh`|남은 가제보 · 브리지 끄기|

\---

## 2\. 미리 확인할 것

* WSL(Ubuntu 22.04) 에 ROS 2 Humble 과 `\\\~/vrx\\\_ws` (VRX) 가 빌드되어 있을 것
* Windows MATLAB 에 ROS Toolbox 가 있을 것
* **`ROS\\\_DOMAIN\\\_ID` 는 7** — `termproject\\\_setup.m` 의 `ros\\\_domain\\\_id` 와 WSL 이 같아야 토픽이 보인다.
WSL 은 비대화형이라 `.bashrc` 를 건너뛰므로 **명령마다 `export ROS\\\_DOMAIN\\\_ID=7` 을 붙인다.**
* 가제보를 다루는 터미널(월드 · `gz topic` · `view.sh` · `rec\\\_gazebo.py`)에는 **같은 `GZ\\\_PARTITION`** 을 준다 (아래는 `hy1`).
* MATLAB 에서 WSL 폴더 경로: `\\\\\\\\wsl.localhost\\\\Ubuntu-22.04\\\\home\\\\rkdgk\\\\Capstone-Design\\\\termproject\\\\termproject`

\---

## 3\. 실행 순서

### 3-1. MATLAB — 경로와 설정 (매번)

```matlab
cd('\\\\\\\\wsl.localhost\\\\Ubuntu-22.04\\\\home\\\\rkdgk\\\\Capstone-Design\\\\termproject\\\\termproject')
addpath(pwd);  clear functions;  rehash
which W08\\\_dock\\\_animate          % termproject\\\\termproject\\\\ 의 것이어야 한다 (강의자료 사본이면 rmpath)
termproject\\\_setup
```

### 3-2. WSL — 월드 띄우기 (터미널 1)

```bash
cd \\\~/Capstone-Design/termproject/TP\\\_haeyang \\\&\\\& export ROS\\\_DOMAIN\\\_ID=7 GZ\\\_PARTITION=hy1 \\\&\\\& bash run\\\_haeyang.sh lite shot
```

* 첫 인자: 배 사양 `lite`(권장) · `ultralite` · `full`
* 둘째 인자: `gui` · `headless` · `shot`(녹화용 창 크기)
* 배 URDF 가 없으면 `TP\\\_vrx\\\_lite/make\\\_wamv\\\_term.sh` 로 먼저 만든다 (자동)

### 3-3. WSL — 인지 · 회피 노드 (터미널 2 · 3 · 4)

```bash
cd \\\~/Capstone-Design/termproject/TP\\\_vrx\\\_lite \\\&\\\& export ROS\\\_DOMAIN\\\_ID=7 \\\&\\\& source /opt/ros/humble/setup.bash \\\&\\\& python3 gate\\\_follower.py
cd \\\~/Capstone-Design/termproject/TP\\\_vrx\\\_lite \\\&\\\& export ROS\\\_DOMAIN\\\_ID=7 \\\&\\\& source /opt/ros/humble/setup.bash \\\&\\\& python3 bay\\\_picker.py
cd \\\~/Capstone-Design/termproject/lidar      \\\&\\\& export ROS\\\_DOMAIN\\\_ID=7 \\\&\\\& bash run\\\_ca\\\_nodes.sh
```

노드가 없어도 모델은 돈다 — 해당 기능만 꺼진 채 간다.

|노드가 없으면|모델은|
|-|-|
|`gate\\\_follower.py`|게이트 구간을 LOS 만으로 지난다|
|`bay\\\_picker.py`|`bay\\\_wait` 초 뒤 기본 베이(`dock\\\_east`)로 간다|
|`run\\\_ca\\\_nodes.sh`|장애물 구간을 경유점(LOS)만으로 지난다|

### 3-4. WSL — 배를 풀기

```bash
cd \\\~/Capstone-Design/termproject/TP\\\_haeyang \\\&\\\& export ROS\\\_DOMAIN\\\_ID=7 GZ\\\_PARTITION=hy1 \\\&\\\& gz topic -t /vrx/release -m gz.msgs.Empty -p ""
```

### 3-5. MATLAB — 주행

```matlab
open\\\_system('termproject')      % Run 을 누른다
```

* GCS 창(위성지도 · 상태 타임라인)이 뜨고 배가 움직인다.
* StopTime 이 `inf` 다 — 종료 게이트 뒤에 멈추면 **Stop** 을 누른다. 끝나면 결과 그림이 나온다.

\---

\---

## 4. 설정 바꾸기 — `termproject/termproject\\\_setup.m`

|절|내용|대표 변수|
|-|-|-|
|1|웨이포인트 경로 · 장애물 경유점|`wp\\\_north` · `wp\\\_east` · `obs\\\_north` · `obs\\\_east`|
|2|로이터링|`loiter\\\_wp` · `loiter\\\_radius` · `loiter\\\_turns` · `u\\\_ref`|
|3 · 4 · 5|제어 게인 · 운동모델 · 추진기||
|6|도킹|`dock\\\_north` · `dock\\\_east` · `dock\\\_deg` · `dock\\\_dwell`|
|7|실시간 그림|`animate` · `animate\\\_every` · `boat\\\_scale`|
|8|출발점 · VRX 스폰 위치|`start\\\_north` · `spawn\\\_north`|
|11|장애물회피 (라이다)|`oa\\\_on` · `oa\\\_legs` · `oa\\\_timeout`|
|12|항로추종 (카메라 게이트)|`gate\\\_on` · `gate\\\_legs`|
|13|위치유지|`hold\\\_wp` · `hold\\\_time` · `hold\\\_radius`|
|14|베이 고르기 (카메라)|`bay\\\_on` · `bay\\\_east` · `bay\\\_wait`|
|15|장애물 구간|`obs\\\_on` · `Delta\\\_obs` · `u\\\_obs`|
|16|위성지도 GCS|`map\\\_gcs` · `geo\\\_lat0` · `geo\\\_lon0` · `map\\\_basemap`|

`oa\\\_on` · `gate\\\_on` · `bay\\\_on` 을 0 으로 두면 그 기능을 끄고 비교할 수 있다.
값을 바꾼 뒤에는 `termproject\\\_setup` 을 다시 실행하고 Run 한다.

### 임무 상태 (GCS 타임라인의 번호)

|mode|상태|하는 일|
|-|-|-|
|1|WpFollow|LOS 로 웨이포인트를 따라감|
|2|Loiter|지점 둘레를 정해진 바퀴만큼 선회|
|3|Dock|접근점 → 선수각 맞추고 정지 → 옆걸음으로 베이 진입|
|4|Finish|마지막 웨이포인트에서 위치 유지|
|5|Hold|위치유지 지점에서 정지 (도킹 앞이면 도크를 보고 베이 결정을 기다림)|
|6|Undock|선수각 그대로 옆걸음으로 접근점까지 나옴|
|7|Berthed|선석에서 `dock\\\_dwell` 초 정지|

\---

## 5. 모델을 다시 만들 때

`termproject\\\_oa.slx` 는 `termproject.slx` 의 복사본에 패치(`patch\\\_tp\\\_loiter` · `patch\\\_tp\\\_mission` · `patch\\\_tp\\\_obs`)와
이음새(카메라 게이트 · 라이다 회피)를 붙여 만든 것이다.

```matlab
termproject\\\_setup
build\\\_tp\\\_avoid          % termproject.slx -> termproject\\\_oa.slx (지우고 새로 짓는다)
```

패치는 이미 적용된 모델이면 건너뛴다. `termproject.slx` 에 남은 것은 그대로 `termproject\\\_oa.slx` 로 옮겨 가므로,
원본을 먼저 고친다 (예: `remove\\\_tp\\\_stuck('termproject')` 뒤에 빌드).

\---

## 6. 끝낼 때 (반드시)

남은 `gz sim` 이 메모리를 수십 GB 까지 먹어 PC 가 멈출 수 있다.

1. 각 터미널에서 `Ctrl+C`
2. 그래도 남으면

```bash
bash \\\~/Capstone-Design/termproject/TP\\\_vrx\\\_lite/stop\\\_vrx.sh          # 끄기
bash \\\~/Capstone-Design/termproject/TP\\\_vrx\\\_lite/stop\\\_vrx.sh check    # 남은 것만 보기
```

`stop\\\_vrx.sh` 는 **프로세스 이름으로** 끈다 — 같은 PC 에 다른 가제보가 떠 있으면 그것까지 끈다.

\---



