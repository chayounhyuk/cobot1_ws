"""launch 연결 순서 오프라인 검사 (로봇·프로세스 실행 없음). ws_dsr·ws_cobot1 source 후 python3 -m pytest -q test"""
import importlib.util
import os
from types import SimpleNamespace

import pytest
from launch import LaunchContext

HERE = os.path.dirname(os.path.abspath(__file__))


def load(name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(HERE, "..", "launch", name))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def commands(module, **config):
    """성공(종료 코드 0)이 이어질 때 실행되는 명령 순서와, 첫 단계 실패 시 다음 단계를 안 띄우는지."""
    ctx = LaunchContext()
    ctx.launch_configurations.update(config)
    actions = module.setup(ctx)
    order = [" ".join(part[0].perform(ctx) for part in actions[0].cmd)]
    for handler in actions[1:]:
        out = handler.event_handler.handle(SimpleNamespace(returncode=0), ctx)
        if hasattr(out[1], "cmd"):
            order.append(" ".join(part[0].perform(ctx) for part in out[1].cmd))
    failed = actions[1].event_handler.handle(SimpleNamespace(returncode=1), ctx)
    assert [type(a).__name__ for a in failed] == ["LogInfo", "EmitEvent"]
    return order


def test_full_scenario_order():
    order = commands(load("takoyaki.launch.py"), gas_on="true", gas_off="true", gas_speed="60", brush="true",
                     sauce="true",
                     count="1", step2_speed="50", cells="")
    assert order == [
        "ros2 run step6_turn_gas_on_off gas_knob on 60",
        "ros2 run step1_brush_oil brush_oil --execute --yes --count 1",  # 2026-12-17 HMI: 주문 개수만큼
        "ros2 run step2_place_on_griddle takoyaki_pick_and_place 50 --count 1",
        "ros2 run step3_flip_with_awl step3_run --no-step --cells T1-0",
        "ros2 run step4_pack_to_box pack_to_box --no-step --cells T1-0",
        "ros2 run step5_apply_sauce sauce --run --speed 50 --force 40",
        "ros2 run step6_turn_gas_on_off gas_knob off 60",
    ]


def test_skip_gas_and_brush():
    order = commands(load("takoyaki.launch.py"), gas_on="false", gas_off="false", gas_speed="60", brush="false", sauce="false",
                     count="4", step2_speed="50", cells="")
    assert order[0].startswith("ros2 run step2_place_on_griddle") and len(order) == 3
    assert order[2].endswith("--cells T1-0 T1-1 T1-2 T1-3")


def test_cells_must_be_placed():
    with pytest.raises(RuntimeError):
        commands(load("takoyaki.launch.py"), gas_on="false", gas_off="false", gas_speed="60", brush="false",
                 sauce="false", count="2", step2_speed="50", cells="T1-3")
