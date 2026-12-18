"""전체 시나리오 (지금까지 연결된 부분): 가스 켜기 → 붓 기름칠 → step2 놓기 → step3 뒤집기 → step4 포장·송곳 반납
→ step5 소스·가쓰오부시 → 가스 끄기.

    ros2 launch takoyaki_scenario takoyaki.launch.py                     가스 켜기 + 공 4개
    ros2 launch takoyaki_scenario takoyaki.launch.py count:=1            가스 켜기 + 공 1개 (T1-0)
    ros2 launch takoyaki_scenario takoyaki.launch.py gas_on:=false       가스 켜기 빼고
    ros2 launch takoyaki_scenario takoyaki.launch.py brush:=false        붓 기름칠 빼고
    ros2 launch takoyaki_scenario takoyaki.launch.py sauce:=false        소스·가쓰오부시 빼고
    ros2 launch takoyaki_scenario takoyaki.launch.py gas_off:=false      마지막 가스 끄기 빼고
    ros2 launch takoyaki_scenario takoyaki.launch.py count:=2 from:=step4   포장부터 이어서 (실패 뒤 남은 단계만)

붓 기름칠은 step1_brush_oil 을 GO 입력 없이 (brush_oil --execute --yes),
소스는 step5_apply_sauce 를 전체 속도 50%·그리퍼 힘 40 N 으로 맞춘 뒤 (sauce --run --speed 50 --force 40) 부른다.
가스 끄기는 맨 마지막 (gas_knob off, 손잡이가 켜진 상태여야 함. 가스 켜기를 뺐다면 손잡이 상태를 확인할 것).
앞 단계가 성공(종료 코드 0)으로 끝나야 다음 단계를 시작한다. 키보드 입력 없이 연속 실행한다.
팔을 움직이기 전 통신 문제(종료 코드 3)면 드라이버가 돌아올 때까지 기다렸다가 그 단계를 다시 실행한다 (launch_chain).
Ctrl+C 는 로봇을 멈추지 않는다. 멈출 때는 펜던트 / 비상정지.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from takoyaki_scenario.launch_chain import chain, place_flip_pack


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    # 2026-12-17 HMI: speed:=N 이면 모든 단계 전체 속도를 N% 로 (가스·step2·소스는 인자, step1·3·4 는 TAKOYAKI_SPEED).
    # 비우면 예전처럼 단계마다 기본값 (가스 gas_speed, step2 step2_speed, 나머지 50).
    speed = context.launch_configurations.get("speed", "").strip()   # 없으면 예전 방식
    if speed and not (speed.isdigit() and 1 <= int(speed) <= 100):
        raise RuntimeError(f"speed 는 1~100 (%): {speed!r}")
    gas_speed = speed or arg("gas_speed")
    env = {"TAKOYAKI_SPEED": speed} if speed else None
    steps = []
    if arg("gas_on").lower() in ("true", "1", "yes"):
        steps.append(("gas_on", ["ros2", "run", "step6_turn_gas_on_off", "gas_knob", "on", gas_speed]))
    if arg("brush").lower() in ("true", "1", "yes"):
        steps.append(("brush", ["ros2", "run", "step1_brush_oil", "brush_oil", "--execute", "--yes",
                                "--count", arg("count")]))  # 2026-12-17 HMI: 주문 개수만큼 칠함
    steps += place_flip_pack(int(arg("count")), speed or arg("step2_speed"), arg("cells").split())
    if arg("sauce").lower() in ("true", "1", "yes"):
        steps.append(("sauce", ["ros2", "run", "step5_apply_sauce", "sauce", "--run", "--speed", speed or "50", "--force", "40"]))
    if arg("gas_off").lower() in ("true", "1", "yes"):
        steps.append(("gas_off", ["ros2", "run", "step6_turn_gas_on_off", "gas_knob", "off", gas_speed]))
    # 2026-12-18 cha: from:=<단계> 면 그 단계부터 이어서 (실패 뒤 현장을 정리하고 남은 단계만 할 때)
    start = context.launch_configurations.get("from", "").strip()
    if start:
        names = [name for name, _ in steps]
        if start not in names:
            raise RuntimeError(f"from:={start} 는 이번 실행에 없는 단계입니다. 가능: {' '.join(names)}")
        steps = steps[names.index(start):]
    return chain(steps, env)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gas_on", default_value="true", description="처음에 가스 켜기 (true/false)"),
        DeclareLaunchArgument("gas_off", default_value="true", description="맨 마지막에 가스 끄기 (true/false)"),
        DeclareLaunchArgument("gas_speed", default_value="60", description="가스 켜기·끄기 전체 속도 % (2026-12-16 30 → 60, 손잡이 근처는 실제 속도 그대로)"),
        DeclareLaunchArgument("brush", default_value="true", description="가스 켜기 다음 붓 기름칠 (true/false)"),
        DeclareLaunchArgument("sauce", default_value="true", description="step4 다음 소스·가쓰오부시 (true/false)"),
        DeclareLaunchArgument("speed", default_value="", description="모든 단계 전체 속도 % (비우면 단계마다 기본값)"),
        DeclareLaunchArgument("from", default_value="",
                              description="이 단계부터 이어서 (gas_on brush step2 step3 step4 sauce gas_off, 비우면 처음부터)"),
        DeclareLaunchArgument("count", default_value="4", description="step2 가 옮길 공 개수 (1~4)"),
        DeclareLaunchArgument("step2_speed", default_value="50", description="step2 전체 속도 %"),
        DeclareLaunchArgument("cells", default_value="", description="step3·4 칸 (비우면 count 개만큼 T1-0 부터)"),
        OpaqueFunction(function=setup),
    ])
