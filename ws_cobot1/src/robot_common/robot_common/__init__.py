"""모든 step이 함께 쓰는 공통 기능. step끼리는 서로 import하지 않고 공통 기능은 여기서만 가져온다.

불러올 때 ROS 연결이나 장치 요청을 하지 않는다.
  config: TCP 이름, 운전 모드, RG2·DRL 대기 기준값    poses: 홈 관절각과 홈 자세
  robot_mode, tcp: 실물·대기·자동 모드 확인, TCP 준비    connection: 로봇 연결, 서비스 호출, DRL 전송·대기
  rg2, gripper: RG2 서비스 통신, 열기·잡기·힘            checks, geometry, motion_settings: 좌표·관절 검사와 회전 계산
  m0609_model: URDF 정기구학 (오프라인 검사)          virtual, virtual_motion: 가상 로봇(teamsodvir) 시험 도구
(drl: 팀원판 step2·step7 용 DRL 문자열 함수는 이 작업공간에서 쓰지 않아 2026-12-17 삭제)
"""
