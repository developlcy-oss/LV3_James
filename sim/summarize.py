#!/usr/bin/env python3
"""시뮬레이션 실행 결과 요약. 물체가 맞는 수거함에 들어갔는지는 Isaac 의 실제 위치로 판정한다.

  python3 sim/summarize.py sim/runs/<실행>
"""
import glob
import json
import os
import re
import sys


def load_final(path):
    try:
        text = open(path).read()
    except OSError:
        return None
    for line in text.splitlines():
        line = line.strip()
        if line.startswith('{'):
            return json.loads(line)
    return None

def state_at(transitions, wall):
    """mission.log 의 상태 전이 [(벽시계, '이전 → 다음')] 에서 그 시각의 상태."""
    cur = '시작 전'
    for t, text in transitions:
        if t > wall:
            break
        cur = text.split('→', 1)[1].split('(', 1)[0].strip()
    return cur


def truth_report(run, sc):
    """truth.jsonl (sim/truth_log.py): AMCL 오차, 물품이 쓰러진·떨어진 시각과 그때 미션 상태."""
    rows = []
    try:
        rows = [json.loads(l) for l in open(os.path.join(run, 'truth.jsonl')) if l.strip()]
    except (OSError, ValueError):
        pass
    if not rows:
        return []
    out = []
    errs = [((r['base'][0] - r['amcl'][0]) ** 2 + (r['base'][1] - r['amcl'][1]) ** 2) ** 0.5
            for r in rows if 'base' in r and 'amcl' in r]
    if errs:
        out.append(f'AMCL 위치 오차 (실제 대비): 평균 {sum(errs) / len(errs):.3f} m, 최대 {max(errs):.3f} m '
                   f'(0.10 m 넘은 시간 {sum(e > 0.10 for e in errs)} s)')
    transitions = []
    try:
        for l in open(os.path.join(run, 'mission.log')):
            m = re.match(r'\[\w+\] \[([0-9.]+)\] \[mission_manager\]: (\w+ → \w+.*)', l)
            if m:
                transitions.append((float(m.group(1)), m.group(2)))
    except OSError:
        pass
    # 물품 z 는 바닥면 원점: 받침대 위 0.07, 바닥에 서면 ≈0, 누우면 반지름(0.027~0.033). 0.045 아래 = 바닥·수거함 바닥
    for obj in sc['objects']:
        for r in rows:
            p = r.get('objects', {}).get(obj['name'])
            if p and p[2] < 0.045:
                out.append(f'  {obj["name"]} 바닥에 닿음: 위치 ({p[0]:.2f}, {p[1]:.2f}), 미션 상태 '
                           f'{state_at(transitions, r.get("wall", 0.0))} (sim {r["t"]:.0f} s)')
                break
    return out


def main(run):
    sc = json.load(open(os.path.join(run, 'scenario.json')))
    here = os.path.dirname(os.path.abspath(__file__))
    if sc.get('world') == 'project3':  # 발제 경기장: 물품·수거함은 에셋 좌표
        sys.path.insert(0, here)
        import p3_assets
        a = p3_assets.arena()
        sc['objects'] = [{'name': i['name'], 'class': i['class'], 'xy': i['xy']} for i in p3_assets.round_items(sc['round'])]
        sc['bins'] = [{'class': b['class'], 'xy': b['xy']} for b in a['bins']]
        half = [p3_assets.BIN['depth'] / 2, p3_assets.BIN['width'] / 2]
    else:
        shapes = json.load(open(os.path.join(here, 'objects.json')))
        half = [v / 2 for v in shapes['bin']['inner']]
    final = load_final(os.path.join(run, 'final_objects.txt'))
    out = [f"시나리오: {sc.get('description', '')}"]

    cycles, end = [], None
    for f in sorted(glob.glob(os.path.join(run, 'mission_*.jsonl'))):
        for line in open(f):
            d = json.loads(line)
            if d.get('type') == 'cycle':
                cycles.append(d)
            elif d.get('type') == 'mission_end':
                end = d
    out.append(f'미션 사이클 {len(cycles)}개: 성공 {sum(c["result"] == "ok" for c in cycles)}, '
               f'실패 {sum(c["result"] != "ok" for c in cycles)}')
    for c in cycles:
        out.append(f'  #{c["cycle"]} {c["class"]:6s} {c["result"]:4s} {c["cycle_time_s"]:6.1f}s  {c.get("reason", "")[:90]}')
    if end:
        out.append(f'미션 종료: {end.get("reason", "")}')

    try:
        vlm = [l.split('VLM 판단', 1)[1].strip() for l in open(os.path.join(run, 'mission.log')) if 'VLM 판단' in l]
    except OSError:
        vlm = []
    if vlm:
        out.append(f'VLM 판단 {len(vlm)}회:')
        out += ['  ' + re.sub(r'\s+', ' ', v)[:160] for v in vlm]

    ok_all = final is not None
    out.append('배치 판정 (실제 위치):')
    if final is None:
        out.append('  실제 위치를 받지 못함 (/sim/ground_truth/objects)')
    for obj in sc['objects']:
        p = final.get(obj['name']) if final else None
        if p is None:
            ok_all = False
            continue
        where = None
        for b in sc['bins']:
            if abs(p[0] - b['xy'][0]) <= half[0] and abs(p[1] - b['xy'][1]) <= half[1]:
                where = b['class']
        moved = ((p[0] - obj['xy'][0]) ** 2 + (p[1] - obj['xy'][1]) ** 2) ** 0.5
        good = where == obj['class']
        ok_all &= good
        out.append(f'  {obj["name"]:10s} → {where or "수거함 밖":8s} {"OK" if good else "X "} '
                   f'(최종 {p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f} / 처음 위치에서 {moved:.2f} m)')
    out += truth_report(run, sc)
    out.append('결과: 전부 성공' if ok_all else '결과: 실패 있음')
    print('\n'.join(out))


if __name__ == '__main__':
    main(sys.argv[1])
