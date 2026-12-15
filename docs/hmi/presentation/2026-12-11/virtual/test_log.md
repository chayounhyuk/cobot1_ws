# ROBOT KITCHEN · RViz + ROS2 가상 컨트롤러 연동 검증 로그
- 실행 일시: 2026-12-11T09:46:06.220Z
- 저장 경로: `(로컬 경로 생략)`
- 캡처 프레임 수: 516장

| 경과(s) | 단계 | 내용 | 세부 데이터 |
|---|---|---|---|
| 0.00s | `SETUP` | HMI 초기화 및 로봇 초기 자세 확인 | `{}` |
| 5.43s | `INIT` | 장비·제어 화면 로드 및 ROS2 가상 컨트롤러 연결 확인 | `{"state":1,"joints_deg":[0,0,0,0,0,0]}` |
| 6.92s | `MOVE_START` | Move 명령 후 로봇 이동 중 상태 확인 (RViz + HMI 3D) | `{"j1_deg":5.1,"moving":true}` |
| 9.00s | `ESTOP_DURING_MOVE` | Move 중 모의 비상정지 작동 및 로봇 정지·HMI 경고 표시 확인 | `{"j1_after_stop_deg":14.53,"notice":"모의 비상정지 활성 · 설정에서 해제 후 작업을 재개하세요.","badge":"모의 비상정지"}` |
| 9.47s | `ESTOP_RELEASE` | 시스템 설정에서 모의 비상정지 해제 확인 | `{}` |
| 10.80s | `GRIP_START` | Grip 닫기 동작 중 확인 | `{"finger_deg":8.11}` |
| 12.64s | `ESTOP_DURING_GRIP` | Grip 중 모의 비상정지 작동 및 그리퍼 정지 확인 | `{"finger_stopped_deg":29.88}` |
| 14.24s | `GRIP_RECOVER` | 비상정지 해제 후 Grip 열기 정상 복구 확인 | `{}` |
| 21.27s | `HOME_REACHED` | 모의 홈 자세 도달 및 기준 TCP 좌표 확인 | `{"tcp":{"X":251.7,"Y":123.3,"Z":346.8,"RX":163.5,"RY":15.2,"RZ":173.7}}` |
| 22.09s | `MANUAL_TARGET_1_SENT` | 수동 운전 임의 좌표 1 입력 및 목표로 이동 실행 | `{"target1":{"X":331.7,"Y":3.3,"Z":276.8}}` |
| 23.42s | `MANUAL_MOVING_3D` | 수동 이동 중 HMI 3D 그래픽 및 실시간 TCP 좌표 변화 확인 | `{"midPose":{"X":308.9,"Y":56.8,"Z":303.6,"RX":164.1,"RY":14.7,"RZ":174.2}}` |
| 25.15s | `MANUAL_TARGET_1_ARRIVED` | 목표 좌표 1 도달 확인 (ROS2 + RViz + HMI 3D) | `{"arrived1":{"X":331.7,"Y":3.3,"Z":276.8,"RX":163.5,"RY":15.2,"RZ":173.7}}` |
| 25.30s | `MANUAL_TARGET_2_SENT` | 수동 운전 임의 좌표 2 입력 및 목표로 이동 실행 | `{"target2":{"Y":223.3,"Z":336.8}}` |
| 29.16s | `MANUAL_TARGET_2_ARRIVED` | 목표 좌표 2 도달 확인 | `{"arrived2":{"X":331.7,"Y":223.3,"Z":336.8,"RX":163.5,"RY":15.2,"RZ":173.7}}` |
| 29.71s | `HISTORY_CHECK` | 알람 및 작업 이력 페이지(SQLite) 기록 확인 | `{}` |
| 30.57s | `KIOSK_AND_GANTT_OK` | 고객 주문 및 관리자 간트차트 정상 동작 확인 | `{}` |
