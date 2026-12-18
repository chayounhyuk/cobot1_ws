"""Work cell and tool settings for the 3D view, read from workcell.yaml and tools.yaml beside this file.

Both files are meant to be edited by hand when the team's integrated code arrives (taught points,
add_tcp values). A broken file never stops the HMI: the built-in defaults are used and the error is
shown in the 3D caption.
"""
from math import cos, radians, sin
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
WORKCELL_FILE = HERE / 'workcell.yaml'
TOOLS_FILE = HERE / 'tools.yaml'

DEFAULT_WORKCELL = dict(
    floor_z=-47.0,
    balls=dict(count=4, diameter=30.0, held_width=[28.6, 34.0]),
    tray=dict(source='taught', holes=[[565.99, -315.46, 79.67], [566.19, -283.45, 77.88],
                                      [566.39, -251.43, 76.09], [566.59, -219.42, 74.3]]),
    pan=dict(source='taught', holes=[[379.89, -92.09, 186.14], [412.7, -91.78, 186.57],
                                     [379.65, -58.88, 186.99], [413.31, -57.68, 186.25]]),
    gas_knob=dict(source='taught', at=[405.56, -240.02, 167.3]),
    plate=dict(source='assumed', at=[560.0, 60.0, -47.0], diameter=100.0),
    items=[],
    stove=True,
)
DEFAULT_TOOLS = dict(
    default='gripper',
    tools=dict(gripper=dict(name='그리퍼', match=['GripperDA_v1'], tcp=[0, 0, 208.4, 0, 0, 0], shape=[])),
    steps={},
)


def _point(value, n=3):
    if not isinstance(value, (list, tuple)) or len(value) != n:
        raise ValueError(f'{n}개 숫자 필요: {value!r}')
    return tuple(float(v) for v in value)


def load_workcell(path=WORKCELL_FILE):
    """(settings dict, error text or '')."""
    try:
        data = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
        cell = dict(DEFAULT_WORKCELL, **data)
        cell['floor_z'] = float(cell['floor_z'])
        lo, hi = (float(v) for v in cell['balls'].get('held_width', (28.6, 34.0)))
        if not 0 < lo < hi:
            raise ValueError('balls.held_width 는 [작은 값, 큰 값] mm')
        cell['balls'] = dict(count=int(cell['balls']['count']), diameter=float(cell['balls']['diameter']), held_width=(lo, hi))
        if cell.get('pan2'):
            cell['pan2'] = dict(cell['pan2'], holes=[_point(p) for p in cell['pan2']['holes']])
        for key in ('tray', 'pan'):
            holes = [_point(p) for p in cell[key]['holes']]
            if len(holes) < cell['balls']['count']:
                raise ValueError(f'{key} 자리가 공 개수보다 적음')
            cell[key] = dict(cell[key], holes=holes)
        for key in ('cells', 'oil_points'):
            if cell['pan'].get(key):
                cell['pan'][key] = [_point(p) for p in cell['pan'][key]]
                if len(cell['pan'][key]) < cell['balls']['count']:
                    raise ValueError(f'pan.{key} 자리가 공 개수보다 적음')
        cell['gas_knob'] = dict(cell['gas_knob'], at=_point(cell['gas_knob']['at']))
        cell['stove'] = bool(cell.get('stove', True))
        cell['plate'] = dict(cell['plate'], at=_point(cell['plate']['at']), diameter=float(cell['plate'].get('diameter', 100)))
        items = []
        for item in cell.get('items') or []:
            shape = item.get('shape', 'box')
            size = _point(item.get('size'), 2 if shape == 'cylinder' else 3)  # cone: [아래 지름, 위 지름, 높이]
            at = _point(item['at']) if item.get('at') is not None else None
            if shape == 'bottle':  # profile: [[높이, 지름], ...] 아래에서 위로
                item = dict(item, profile=[_point(p, 2) for p in item['profile']])
            items.append(dict(item, shape=shape, size=size, at=at, color=_point(item.get('color', [150, 150, 150])),
                              name=str(item.get('name', item.get('id', '장비')))))
        cell['items'] = items
        return cell, ''
    except Exception as error:  # noqa: BLE001 - any bad file falls back to the defaults
        return load_defaults(DEFAULT_WORKCELL), f'workcell.yaml 오류 · 기본값 사용 ({error})'


def load_defaults(cell):
    cell = dict(cell)
    for key in ('tray', 'pan'):
        cell[key] = dict(cell[key], holes=[tuple(p) for p in cell[key]['holes']])
    cell['gas_knob'] = dict(cell['gas_knob'], at=tuple(cell['gas_knob']['at']))
    cell['plate'] = dict(cell['plate'], at=tuple(cell['plate']['at']))
    return cell


def load_tools(path=TOOLS_FILE):
    """(settings dict, error text or '')."""
    try:
        data = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
        tools = {}
        for key, tool in (data.get('tools') or {}).items():
            tcp = tool.get('tcp')
            tools[key] = dict(
                tool, key=key, name=str(tool.get('name', key)),
                match=[str(m) for m in tool.get('match') or []],
                tcp=_point(tcp, 6) if tcp is not None else None,
                grip=dict(tool['grip'], pose=_point(tool['grip']['pose'], 6), closed=float(tool['grip']['closed']))
                if tool.get('grip') else None,
                shape=[dict(size=_point(s['size']), at=_point(s['at']), color=_point(s.get('color', [120, 120, 120])))
                       for s in tool.get('shape') or []])
        default = data.get('default', 'gripper')
        if default not in tools:
            raise ValueError(f'default 도구 {default!r} 가 tools 에 없음')
        steps = {str(k): str(v) for k, v in (data.get('steps') or {}).items()}
        missing = [v for v in steps.values() if v not in tools]
        if missing:
            raise ValueError(f'steps 에 없는 도구: {missing}')
        return dict(default=default, tools=tools, steps=steps), ''
    except Exception as error:  # noqa: BLE001
        tools = {k: dict(v, key=k, tcp=tuple(v['tcp'])) for k, v in DEFAULT_TOOLS['tools'].items()}
        return dict(DEFAULT_TOOLS, tools=tools), f'tools.yaml 오류 · 기본값 사용 ({error})'


def resolve(tools, tcp_name=None, step=None):
    """Which tool is in the hand and which TCP the coordinates use.

    tcp_name: the controller's current TCP name ('' none, None not received).
    step: the current process step (topic or order plan), for tools without their own TCP (sauce).
    Returns dict(tool, tcp_tool, tcp, note): tool = drawn tool key, tcp_tool = tool whose TCP is in use,
    tcp = 6 numbers or None when the TCP values are not entered yet.
    """
    by_name = {name: key for key, tool in tools['tools'].items() for name in tool['match']}
    default = tools['default']
    if tcp_name and tcp_name in by_name:
        tcp_tool = by_name[tcp_name]
        note = ''
    elif tcp_name:
        tcp_tool = default
        note = f'TCP "{tcp_name}" 는 tools.yaml 에 없음'
    else:
        tcp_tool = default
        note = 'TCP 이름 미수신' if tcp_name is None else ''
    tool = tcp_tool
    step_tool = tools['steps'].get(step or '')
    if tcp_tool == default and step_tool:
        # A tool that uses the gripper TCP (the sauce bottle) is known only from the process step.
        uses = tools['tools'][step_tool].get('uses_tcp', step_tool)
        if uses == default:
            tool = step_tool
    entry = tools['tools'][tcp_tool]
    tcp = entry['tcp']
    if tcp is None:
        note = note or f'{entry["name"]} TCP 값 미입력 (tools.yaml)'
    return dict(tool=tool, tcp_tool=tcp_tool, tcp=tcp, note=note)


def zyz(a, b, c):
    """Doosan A/B/C (ZYZ, degrees) as a 3x3 row-major rotation."""
    a, b, c = radians(a), radians(b), radians(c)
    ca, sa, cb, sb, cc, sc = cos(a), sin(a), cos(b), sin(b), cos(c), sin(c)
    return ((ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb),
            (sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb),
            (-sb * cc, sb * sc, cb))
