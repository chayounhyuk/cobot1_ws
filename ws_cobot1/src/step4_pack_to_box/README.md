# step4_pack_to_box

송곳을 쥔 채(step3 끝 자세) 판 T1 의 뒤집힌 공 4개를 하나씩 찍어 포장대로 옮겨 빼고, 끝나면 송곳을 거치대에 반납한다.
TCP `Skewer` (0,0,337.5) / Tool `Skewer_Weight`. 그리퍼는 Modbus (`/onrobot/sendCommand`).

## 실행
```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 run step4_pack_to_box pack_to_box              # 칸마다 / 포장대 하강 전 / 반납 전 Enter
ros2 run step4_pack_to_box pack_to_box --no-step    # 연속
ros2 run step4_pack_to_box pack_to_box --preview    # 로봇 연결 없이 DRL 미리보기
ros2 run step4_pack_to_box pack_to_box --return-only  # 송곳 반납만
ros2 run step4_pack_to_box record_pack_poses        # 좌표 기록 (로봇 이동 없음)
```
시작 조건: 펜던트 자동 모드, 송곳을 쥔 상태, 송곳 끝 Z 250 이상. 기본 시작 자세는 step3 끝 자세(MID_J).
경로 검사(제어기 역기구학, 관절 한계·급변·특이점): 경로 구간마다 처음 한 번만 검사하고
`config/preflight_cache.json` 에 저장. 이후 MID_J 에서 시작하면 검사 없이 바로 시작, 다른 자세면 첫 칸까지만 검사.
좌표·칸 순서·동작 설정이 바뀌면 자동으로 다시 전체 검사.

## 다른 단계와 이어서 실행
가스 켜기·붓·step2·step3 와 이어서 실행하는 launch 는 `takoyaki_scenario` 패키지에 있다 (`../takoyaki_scenario/README.md`).

## 동작 (공 하나)
칸 위 Z 270 → 찍기 직전 자세로 수직 하강 → 송곳 축 +10 mm (5 mm/s, |ΔF| ≥ 10 N 이면 정지하고 그대로 들고 감)
→ 꽂은 높이 +90 mm (약 Z 238) → 그 높이로 포장대 위 → BOX 자세까지 수직 하강 → Z −10 mm
→ 송곳 축 −30 mm 고정 후퇴 (벽이 공을 막아 빠짐, 힘 정지 없음, 힘 값 기록) → Z 270 으로 상승 → 다음 칸.

반납: Z 270 으로 거치대 위 → 수직 보호 하강 (15 mm/s, 10 N 이면 그 자리에서 멈추고 그리퍼를 엶) → 45 mm 열기
→ 수직 상승 → TCP `GripperDA_v1` / Tool `Tool Weight` → 홈. 거치대 좌표는 step3 의 `P_GRIP` 을 그대로 쓴다.

## 좌표 / 기록
- `config/pack_poses.json`: T1-0~3 (공에 들어가기 직전), BOX (공을 꽂은 채 빼기 직전)
- `logs/force_*.json`: 실행 중 PC 가 읽은 힘(Base X·Y·Z)과 송곳 끝 좌표. 후퇴 구간 요약은 터미널에도 출력,
  펜던트 로그 `pull force peak` 에는 후퇴 중 송곳 축 방향 최대 힘.

## 오프라인 테스트
ws_dsr, ws_cobot1 source 후 이 폴더에서 `python3 -m pytest -q test` (URDF 모델로 MID_J 에서 4칸 + 반납 전체 검사 포함).
