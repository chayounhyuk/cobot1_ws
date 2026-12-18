# takoyaki_scenario

타코야끼 공정 전체를 순서대로 이어서 실행하는 launch 패키지. 각 단계 코드는 각자 패키지에 있고, 여기는 순서와 연결만 맡는다.
앞 단계가 성공(종료 코드 0)으로 끝나야 다음 단계를 시작하고, 실패하면 거기서 끝낸다 (`takoyaki_scenario/launch_chain.py`).
launch 는 키보드 입력을 받지 못하므로 모든 단계를 입력 없이 실행한다.
Ctrl+C 는 로봇을 멈추지 않는다. 멈출 때는 펜던트 / 비상정지.

| 순서 | 단계 | 실행 | 빼는 옵션 |
|---|---|---|---|
| 1 | 가스 켜기 | `ros2 run step6_turn_gas_on_off gas_knob on 60` | `gas_on:=false` |
| 2 | 붓 기름칠 | `ros2 run step1_brush_oil brush_oil --execute --yes` | `brush:=false` |
| 3 | 타코야끼 놓기 | `ros2 run step2_place_on_griddle takoyaki_pick_and_place 50 --count N` | |
| 4 | 송곳 집기 → 뒤집기 | `ros2 run step3_flip_with_awl step3_run --no-step --cells …` | |
| 5 | 포장 → 송곳 반납 | `ros2 run step4_pack_to_box pack_to_box --no-step --cells …` | |
| 6 | 소스·가쓰오부시 | `ros2 run step5_apply_sauce sauce --run --speed 50 --force 40` | `sauce:=false` |
| 7 | 가스 끄기 | `ros2 run step6_turn_gas_on_off gas_knob off 60` | `gas_off:=false` |

## 실행
```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 launch takoyaki_scenario takoyaki.launch.py                  # 전체, 공 4개
ros2 launch takoyaki_scenario takoyaki.launch.py count:=1         # 공 1개 (T1-0)
ros2 launch takoyaki_scenario takoyaki.launch.py gas_on:=false brush:=false sauce:=false gas_off:=false   # 놓기 → 뒤집기 → 포장만
```
기타 옵션: `gas_speed:=60` (가스 켜기·끄기 전체 속도 %), `step2_speed:=50`, `cells:="T1-0 T1-1"` (step3·4 칸, step2 가 놓는 칸 안에서만).

## 시작 조건
펜던트 자동 모드, 빈 그리퍼, 가스 손잡이 꺼짐, 붓은 거치대, 바닥 첫 줄(pick 0~)에 공, 판 T1 비어 있음, 송곳은 거치대,
소스통·가쓰오부시 통 제자리. RG2 상태 서비스 `/dsr01/rg2/status` (붓·소스 단계), 펜던트 TCP `Brush`/`Brush_Weight` 등록.

## 전체 속도
펜던트 속도 슬라이더와 같은 전체 속도(%)는 제어기에 남아 다음 프로그램이 따라가므로 단계마다 직접 정한다:
가스 60%, 붓 50% (DRL 안에서), step2 50%, step3·4 50%, 소스 50% (`--speed 50`).

## 통신이 잠깐 끊겼을 때 (2026-12-18)
- 각 단계는 **팔을 움직이는 명령을 하나도 보내기 전에** 실패하면(대개 드라이버 응답 없음) 종료 코드 **3** 으로 끝난다.
- launch 는 종료 코드 3 이면 `ros2 run takoyaki_scenario wait_driver` 로 드라이버가 정상(자동 모드·대기·실행 중 DRL 없음)으로
  돌아올 때까지 최대 180초 기다렸다가 **그 단계를 처음부터 다시** 실행한다 (단계마다 최대 3번). 움직이는 도중 실패는 지금처럼 멈춘다.
- 멈춘 뒤 현장을 정리하고 남은 단계만 하려면 `from:=<단계>` (예: `count:=2 from:=step4` → 포장 → 소스 → 가스 끄기).
  단계 이름: gas_on brush step2 step3 step4 sauce gas_off
