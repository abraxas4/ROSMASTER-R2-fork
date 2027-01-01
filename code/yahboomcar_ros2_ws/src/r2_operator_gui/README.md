# r2_operator_gui: R2 운용 앱

RViz 옆에 뜨는 버튼 창입니다. SWIRI의 `swiri_test_gui`(abraxas4/robot-host)와 같은 틀(PyQt5 + rclpy)입니다.
RViz에서는 지금처럼 2D Pose Estimate(위치)와 2D Goal Pose(목표)를 찍습니다.

| 버튼 | 하는 일 (저장소 스크립트) |
|---|---|
| 주행 시작 | `start_saved_map_nav.sh --rviz` (레지스트리의 사용 지도) |
| 맵핑 jog 시작 | 스택 정지 → `start_cartographer_continue.sh <사용 지도의 pbstream>`. 조이스틱으로 직접 주행. 로봇이 서 있을 때만 누를 수 있음 |
| 맵핑 jog 완료 | `save_cartographer_map.sh`(저장, 변환, 새 지도를 사용 지도로 등록) → 저장이 확인되면 맵핑 정지(`R2_SKIP_MAP_SAVE=1 stop_robot_stack.sh`) → 새 지도로 `start_saved_map_nav.sh --rviz` |
| 정지 | `stop_robot_stack.sh` (맵핑 중이면 지도를 저장하고 정지) |
| 지도 보기 ＋ － ↑ ↓ ← → | RViz 지도 화면 확대, 축소, 이동 (터치 화면용). RViz에 마우스 휠과 가운데 버튼 끌기를 보내는 방식(`xdotool`). RViz 창의 오른쪽 부분이 가려지지 않아야 함 |

- 저장이 실패하면 맵핑을 그대로 켜 두고 실패를 알립니다(다시 누를 수 있음).
- 새 지도의 옛 점은 주행 중 `footprint_clearing_enabled`(전체 장애물 지도의 저장 지도 층)가 차체 아래에서 지웁니다.
- 스크립트는 따로 된 세션에서 돌아서, 이 창을 닫아도 로봇 스택은 계속 돕니다.
- RViz 지도 화면은 위에서 내려다보는 평면 보기 `r2_rviz_plugins/TouchTopDown`입니다. 마우스가 있으면 휠로 확대·축소, 가운데 버튼 끌기로 이동하고, 왼쪽 버튼(한 손가락) 끌기는 회전입니다.
- 기록: `~/r2_exports/nav_logs/operator_<시각>.log` (스크립트 출력), `operator_app.log` (앱 자체).

실행: 바탕화면 "R2 운용" 아이콘, 또는 `bash scripts/r2_operator.sh`.
시험: `python3 -m pytest test` (모드 로직 `stack.py`).
