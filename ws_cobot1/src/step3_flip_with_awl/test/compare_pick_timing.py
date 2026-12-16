"""기존 센서 CSV로 분석 결과와 메모리를 비교한다. 로봇 연결은 필요 없다.

~/pick_timings/pick_*.csv가 있는 PC에서 패키지 루트의
PYTHONPATH=. python3 test/compare_pick_timing.py 실행. 팔과 손가락 구간이 일치해야 한다.
"""
import csv
from pathlib import Path
import tracemalloc

from step3_flip_with_awl.pick.timing import analyze


def old_intervals(samples, threshold=0.0005, gap=0.06):
    """이전 방식과 동일한 조건으로 움직인 구간을 구한다."""
    spans = []
    for t, speed in samples:
        if speed <= threshold:
            continue
        if not spans or t - spans[-1][1] > gap:
            spans.append([t, t])
        else:
            spans[-1][1] = t
    return [(a, b) for a, b in spans if b - a >= 0.1]


def baseline(rows, begin, end):
    """비교 기준으로 수정 전의 중간 목록 생성 방식을 재현한다."""
    samples = [(r[0]-begin, max(map(abs, r[7:13]))) for r in rows if begin <= r[0] <= end]
    spans = old_intervals(samples)
    fingers = [(r[0]-begin, r[-1]) for r in rows if begin <= r[0] <= end and r[-1] is not None]
    changes = [(b[0], abs(b[1]-a[1])) for a, b in zip(fingers, fingers[1:])]
    return len(samples), spans, old_intervals(changes, 0.0025, 0.12)


def measure(function, rows):
    """CSV를 읽는 비용은 제외하고 분석 중 최대 추가 메모리만 측정한다."""
    tracemalloc.start()
    result = function(rows, 0, rows[-1][0])
    peak = tracemalloc.get_traced_memory()[1]
    tracemalloc.stop()
    return result, peak


def compare(path):
    """동일한 시간 범위에서 모든 구간의 시작과 끝이 같은지 검사한다."""
    rows = []
    with path.open() as data:
        reader = csv.reader(data)
        next(reader)
        for line in reader:
            row = []
            for value in line:
                row.append(float(value) if value else None)
            rows.append(row)
    before, old_peak = measure(baseline, rows)
    after, new_peak = measure(analyze, rows)
    assert before == after
    print(path.name, after[0], '표본 일치', old_peak, '→', new_peak, 'bytes')


if __name__ == '__main__':
    for path in sorted((Path.home() / 'pick_timings').glob('pick_*.csv')):
        compare(path)
