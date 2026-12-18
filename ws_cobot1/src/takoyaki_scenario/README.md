# takoyaki_scenario · 전체 공정 실행

타코야끼 공정 전체를 순서대로 이어서 실행하는 launch 패키지입니다. 각 단계 코드는 각자 패키지에 있고, 여기는 순서와 연결만 맡습니다.

- 앞 단계가 성공(종료 코드 0)으로 끝나야 다음 단계를 시작하고, 실패하면 거기서 끝냅니다 (`takoyaki_scenario/launch_chain.py`).
- launch 는 키보드 입력을 받지 못하므로 모든 단계를 입력 없이 실행합니다.
- `Ctrl+C` 는 로봇을 멈추지 않습니다. 멈출 때는 펜던트 정지 / 비상정지.

| 순서 | 단계 이름 | 실행하는 명령 | 빼는 옵션 |
|---|---|---|---|
| 1 | `gas_on` | `ros2 run step6_turn_gas_on_off gas_knob on <gas_speed>` | `gas_on:=false` |
| 2 | `brush` | `ros2 run step1_brush_oil brush_oil --execute --yes --count N` | `brush:=false` |
| 3 | `step2` | `ros2 run step2_place_on_griddle takoyaki_pick_and_place <step2_speed> --count N` | |
| 4 | `step3` | `ros2 run step3_flip_with_awl step3_run --no-step --cells …` | |
| 5 | `step4` | `ros2 run step4_pack_to_box pack_to_box --no-step --cells …` | |
| 6 | `sauce` | `ros2 run step5_apply_sauce sauce --run --speed 50 --force 40` | `sauce:=false` |
| 7 | `gas_off` | `ros2 run step6_turn_gas_on_off gas_knob off <gas_speed>` | `gas_off:=false` |

## 실행

```bash
source ~/cobot1_ws/ws_dsr/install/setup.bash && source ~/cobot1_ws/ws_cobot1/install/setup.bash
ros2 launch takoyaki_scenario takoyaki.launch.py count:=1 speed:=50       # 공 1개, 모든 단계 50%
ros2 launch takoyaki_scenario takoyaki.launch.py                          # 공 4개, 단계마다 기본 속도
ros2 launch takoyaki_scenario takoyaki.launch.py count:=2 from:=step4     # 포장부터 이어서
ros2 launch takoyaki_scenario takoyaki.launch.py gas_on:=false brush:=false sauce:=false gas_off:=false   # 놓기 → 뒤집기 → 포장만
```

| 옵션 | 기본값 | 뜻 |
|---|---|---|
| `count` | 4 | 공 개수 (1~4). 붓도 이 개수만큼 칠함 |
| `speed` | (비움) | 모든 단계의 전체 속도 % (1~100). 비우면 아래 단계별 기본값 |
| `gas_speed` | 60 | 가스 켜기·끄기 전체 속도 % (`speed` 가 있으면 무시) |
| `step2_speed` | 50 | 공 놓기 전체 속도 % (`speed` 가 있으면 무시) |
| `cells` | (비움) | 뒤집기·포장할 칸 (예: `"T1-0 T1-1"`). 비우면 `count` 개만큼 T1-0 부터 |
| `from` | (비움) | 이 단계부터 이어서 (`gas_on brush step2 step3 step4 sauce gas_off`) |
| `gas_on`, `brush`, `sauce`, `gas_off` | true | 단계 넣기 / 빼기 |

`speed:=N` 은 가스·공 놓기·소스 단계에는 실행 인자로, 붓·뒤집기·포장 단계에는 환경변수 `TAKOYAKI_SPEED` 로 넘깁니다
(`robot_common/speed.py`). 전체 속도는 제어기에 남아 다음 프로그램이 따라가므로 각 단계가 시작할 때 다시 정합니다.

## 시작 조건

펜던트 자동 모드, 빈 그리퍼, 가스 손잡이 꺼짐, 붓·송곳은 거치대, 바닥 첫 줄(pick 0~)에 공, 판 T1 과 포장 상자는 비어 있음,
소스통·가쓰오부시 통 제자리. RG2 상태 서비스 `/dsr01/rg2/status`, 펜던트에 TCP `GripperDA_v1`·`Skewer`·`Brush` 와 각 Tool 무게 등록.
가스 켜기를 빼고 실행했다면 마지막 가스 끄기 전에 손잡이가 켜진 상태인지 확인하세요.

## 통신이 잠깐 끊겼을 때

- 각 단계는 **팔을 움직이는 명령을 하나도 보내기 전에** 실패하면(대개 드라이버 응답 없음) 종료 코드 **3** 으로 끝납니다.
- launch 는 종료 코드 3 이면 `ros2 run takoyaki_scenario wait_driver` 로 드라이버가 정상(자동 모드 · 대기 상태 · 실행 중 DRL 없음,
  2번 연속)으로 돌아올 때까지 최대 180초 기다렸다가 **그 단계를 처음부터 다시** 실행합니다 (단계마다 최대 3번).
- 움직이는 도중의 실패는 다시 실행하지 않고 멈춥니다. 현장을 정리한 뒤 `from:=<단계>` 로 남은 단계만 실행하세요.

## 오프라인 테스트

```bash
cd ~/cobot1_ws/ws_cobot1/src/takoyaki_scenario && python3 -m pytest -q test   # launch 순서·옵션·재시도 검사
```
