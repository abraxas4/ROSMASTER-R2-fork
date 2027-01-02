# yahboom_r2_hardware

ROSMASTER R2 확장보드(STM32F103)를 ros2_control `SystemInterface`로 감싼 플러그인입니다. Python 라이브러리(Rosmaster_Lib) 없이 C++로 시리얼 프로토콜을 직접 처리합니다.

- 플러그인 이름: `yahboom_r2_hardware/R2SystemHardware`
- 파일:
  - `src/yahboom_protocol.cpp`: 프레임 생성·파싱 (ROS 의존 없음)
  - `src/serial_port.cpp`: POSIX 시리얼 (Linux 전용)
  - `src/r2_system.cpp`: ros2_control 인터페이스, 명령·상태 변환
  - `test/test_yahboom_protocol.cpp`: Rosmaster_Lib와 같은 바이트가 나오는지 확인하는 gtest
- 설정, 실행 방법, 한계, 2단계 계획은 `r2_bringup/README.md`에 있습니다.

```bash
colcon test --packages-select yahboom_r2_hardware && colcon test-result --verbose
```

## 엔코더 원값 (odometry에는 아직 쓰지 않음)

MCU가 `FUNC_REPORT_ENCODER`(0x0D)로 카운트를 보내면, 플러그인이 `/dev/shm/r2_encoder`에 네 개 정수(M1~M4)를 약 10 Hz로 기록합니다. `encoder_ticks_per_rev`는 기본값 0으로 두고, 바퀴 속도 계산은 기존처럼 MCU가 보고한 vx·조향각을 사용합니다.

나중에 엔코더로 속도를 쓰려면 (측정 후):

1. `/dev/shm/r2_encoder`가 갱신되는지 확인함
2. 좌·우 구동륜이 몇 번째 칸인지 확인한 뒤 `encoder_index_left` / `encoder_index_right`를 설정함
3. 한 바퀴당 틱 수를 재서 `encoder_ticks_per_rev`를 0보다 크게 넣고, 필요하면 `encoder_sign_left` / `encoder_sign_right`를 맞춤
4. 그러면 `update_states_from_report()`가 틱 차이로 바퀴 각속도를 계산함

## 종료할 때 모터 정지 (2027-01-02)

- `on_deactivate`에서는 맨 먼저, 그리고 `on_shutdown`과 소멸자에서 STM32에 모터 정지 명령(motion 0,0,0)을 보냅니다(`send_stop`). 종료 때 보내는 정지는 한 번만 나갑니다.
- `on_init`에서 SIGPIPE를 무시합니다. launch 부모가 먼저 죽어 출력 파이프가 끊겨도, 드라이버가 종료 처리 중에 SIGPIPE로 죽지 않고 정지 명령을 보낼 수 있게 하기 위해서입니다.
- 정지 스크립트 `scripts/stop_robot_stack.sh`는 `ros2_control_node`에 SIGINT를 먼저 보내고 최대 2초 기다린 뒤, 예비 모터 정지 명령을 따로 보냅니다. 자세한 순서는 `docs/R2_방향.html` 9절.
