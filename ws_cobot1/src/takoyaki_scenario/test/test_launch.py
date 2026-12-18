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


def text(ctx, proc):
    return " ".join(part[0].perform(ctx) for part in proc.cmd)


def commands(module, **config):
    """성공(종료 코드 0)이 이어질 때 실행되는 명령 순서와, 첫 단계 실패 시 다음 단계를 안 띄우는지.

    2026-12-18: 다음 단계 동작은 앞 단계가 끝날 때 만들어진다 → [프로세스, 끝났을 때 처리] 를 따라간다.
    """
    ctx = LaunchContext()
    ctx.launch_configurations.update(config)
    proc, handler = module.setup(ctx)
    failed = handler.event_handler.handle(SimpleNamespace(returncode=1), ctx)
    assert [type(a).__name__ for a in failed] == ["LogInfo", "EmitEvent"]
    order = [text(ctx, proc)]
    while True:
        out = handler.event_handler.handle(SimpleNamespace(returncode=0), ctx)
        if type(out[-1]).__name__ == "EmitEvent":
            return order
        _, proc, handler = out
        order.append(text(ctx, proc))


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


def base(**extra):
    config = dict(gas_on="true", gas_off="true", gas_speed="60", brush="true", sauce="true",
                  count="1", step2_speed="50", cells="")
    config.update(extra)
    return config


def test_retry_after_driver_comes_back():
    """종료 코드 3 (팔을 움직이기 전 통신 문제) → wait_driver → 같은 단계를 다시 → 성공하면 다음 단계 (2026-12-18)."""
    ctx = LaunchContext()
    ctx.launch_configurations.update(base(**{"from": "gas_off"}))
    proc, handler = load("takoyaki.launch.py").setup(ctx)
    assert text(ctx, proc) == "ros2 run step6_turn_gas_on_off gas_knob off 60"
    for attempt in range(3):
        log, waiter, wait_handler = handler.event_handler.handle(SimpleNamespace(returncode=3), ctx)
        assert text(ctx, waiter) == "ros2 run takoyaki_scenario wait_driver --timeout 180"
        again, handler = wait_handler.event_handler.handle(SimpleNamespace(returncode=0), ctx)
        assert text(ctx, again) == text(ctx, proc)
    gave_up = handler.event_handler.handle(SimpleNamespace(returncode=3), ctx)   # 3번 다시 해도 안 되면 끝
    assert [type(a).__name__ for a in gave_up] == ["LogInfo", "EmitEvent"]
    assert "실패 (종료 코드 3)" in gave_up[0].msg[0].text
    timeout = wait_handler.event_handler.handle(SimpleNamespace(returncode=1), ctx)  # 드라이버가 안 돌아오면 끝
    assert "실패 (종료 코드 3)" in timeout[0].msg[0].text


def test_moving_failure_is_not_retried():
    ctx = LaunchContext()
    ctx.launch_configurations.update(base())
    _, handler = load("takoyaki.launch.py").setup(ctx)
    out = handler.event_handler.handle(SimpleNamespace(returncode=1), ctx)
    assert [type(a).__name__ for a in out] == ["LogInfo", "EmitEvent"]


def test_from_step():
    order = commands(load("takoyaki.launch.py"), **base(count="2", **{"from": "step4"}))
    assert order == ["ros2 run step4_pack_to_box pack_to_box --no-step --cells T1-0 T1-1",
                     "ros2 run step5_apply_sauce sauce --run --speed 50 --force 40",
                     "ros2 run step6_turn_gas_on_off gas_knob off 60"]
    with pytest.raises(RuntimeError):
        commands(load("takoyaki.launch.py"), **base(brush="false", **{"from": "brush"}))
