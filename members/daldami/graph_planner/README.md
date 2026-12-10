# Berlin 그래프 플래너 기준선

2026-12-09 학교 PC 주행의 플래너, PF 초기화, 평가 코드와 수동 출발 세션이다.
원본 ZIP의 기본 속도 상한은 5.8 m/s다. 두 번째 실행 인자 7.0은 ROS 시작 시
speed_cap을 7.0 m/s로 지정한다. 장애물 근접 속도는 2.45 m/s,
계획 제동 가속도는 4.0 m/s², 횡가속도 한계는 5.4 m/s²다.

## 환경과 외부 파일

- 호스트는 Ubuntu 데스크톱, Bash, Python 3, Docker, sudo가 필요하다.
  X11 DISPLAY가 있는 일반 터미널에서 실행한다. 컨테이너에 /tmp/.X11-unix가
  연결되어 있어야 하며, 호스트에 xauth가 있으면 런처가 세션용 쿠키를 전달한다.
- 컨테이너에 ROS 2 Humble과 빌드된 팀 race_stack이 필요하다. 팀 설치에서
  stack_master, particle_filter, race_manager, f1tenth_gym_ros, RViz 및
  f110_msgs 등 ROS 메시지 패키지를 제공한다. 학교에서는 misys:forza_school_gui
  이미지의 forza-school-berlin-gui 컨테이너를 사용했다.
- 컨테이너 Python에는 rclpy, NumPy, SciPy, PyYAML이 필요하다. 맵 복구에는
  Pillow와 Matplotlib도 필요하다. PF 세션은 range_libc를 검사한다. 호환
  사본을 찾지 못하고 SIGILL이 발생하면 팀의 particle_filter/range_libc 소스와
  컨테이너의 빌드 도구로 세션 전용 라이브러리를 재빌드한다.
- 팀 스택의 stack_master/maps/berlin에 berlin.yaml, berlin.png,
  global_waypoints.json, speed_scaling.yaml을 준비한다. berlin_orig.yaml이 있으면
  이 파일이 지정하는 래스터도 필요하다. 어제 주행에서는 해당 맵 디렉터리의
  필수 파일이 모두 있었고, 채점기에 쓰인 웨이포인트의 MD5는
  93c35f1eb1683f0d7652d533d1df9361이었다. 동일 배치를 비교하려면 같은 맵과
  웨이포인트, 팀 시뮬레이터와 race_manager 설정을 사용한다.
- 런처는 이 폴더의 Python 소스로 실행용 ZIP을 만든다. 학교 Docker 이미지,
  맵과 시뮬레이터, 로그, Xauthority 파일은 팀 환경에서 별도로 관리한다.

## 실행 위치 설정

- **BERLIN_CONTAINER**는 호스트의 기존 컨테이너 이름이다. 기본은
  forza-school-berlin-gui다.
- **BERLIN_RACE_WS**는 컨테이너 안의 워크스페이스 절대 경로다. 기본은
  컨테이너 사용자의 ~/forza_ws/race_stack이며, install/setup.bash가 없으면
  /home/misys/forza_ws/race_stack을 확인한다.
- **BERLIN_ORIGINAL_MAP_DIR**은 맵 복구에 사용할 학교 Gym 원본 berlin.yaml과
  berlin.png가 들어 있는 호스트 절대 경로다. 생략하면 기존
  ~/berlin-course-original을 확인한다. 팀 컨테이너의 Berlin 맵 디렉터리가
  완전하면 생략할 수 있다.

## 7.0 m/s 학교 주행 재현

저장소 루트에서 일반 터미널로 실행한다. 런처가 내부에서 sudo를 요청한다.

    bash members/daldami/graph_planner/berlin-school-run.sh 5 7.0

컨테이너 이름이나 워크스페이스가 다르면 환경변수를 함께 지정한다.

    BERLIN_CONTAINER=team-gui BERLIN_RACE_WS=/path/in/container/race_stack bash members/daldami/graph_planner/berlin-school-run.sh 5 7.0

READY가 표시되고 RViz와 결과창이 열리면 Enter로 출발한다. 세션 조건은
Berlin, 시뮬레이터, PF, 그래프 플래너, seed 2026, 장애물 5개 요청, ROS 도메인
78이다. PF 초기 자세는 x=0.50 m, y=1.25 m, yaw=-0.70 rad다. 세션은 첫 양의
/drive 명령부터 180초에 도달하거나, 10랩을 채우거나, 충돌하면 정지한다.
Ctrl+C로 창을 닫는다. 주행 로그와 결과는 호스트의 ~/berlin-school-*에 남는다.

어제 7.0 m/s 주행은 180초 제한에서 무충돌 8랩, 평균 19.015초, 최고 17.880초를
기록했다. 배치 인덱스 4와 5에는 각각 장애물 4개가 놓였다. 다음 명령은
같은 설정에서 속도 상한 기본값 5.8 m/s를 사용한다.

    bash members/daldami/graph_planner/berlin-school-run.sh 5

run_evaluation.py는 별도의 자동 평가 진입점이다. SVG-MPPI와 비교할 때는
팀 svg_mppi 패키지와 해당 파라미터 YAML이 필요하다. ROS 환경에서
run_evaluation.py --help로 평가 인자를 확인할 수 있다.
simulate.py는 독립 시뮬레이션용 코드다.
