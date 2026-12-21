"""Validate a NullRHI manual replay batch. Python 3, standard library only."""
from collections import defaultdict
import argparse
import csv
from itertools import groupby
import math
from pathlib import Path

root = Path(__file__).resolve().parents[1]
cases = [(30, 30, 1.), (60, 60, 1.), (120, 120, 1.), (75, 60, .75)]


def require(ok, why):
    if not ok:
        raise ValueError(why)


def load(path):
    groups = defaultdict(list)
    with path.open(newline='') as file:
        for row in csv.DictReader(file):
            name, event = row.pop('scenario'), row.pop('event')
            data = {key: float(value) for key, value in row.items()}
            require(all(math.isfinite(x) for x in data.values()), 'Non-finite telemetry')
            groups[name].append(dict(event=event, **data))
    return groups


def validate(path, hz, grip, baseline=False):
    print(path.name)
    runs = load(path)
    for name in ['keys', 'pad', 'recover', 'late', 'wall', 'pulse'] + ([] if baseline else ['advice']):
        events = runs[name]
        rows = [x for x in events if x['event'] == 'sample']
        require(rows and events[-1]['event'] == 'reset', f'{name} missing scenario end')
        require(all(abs(x['dt_ms']-1000/hz) < .01 and x['grip'] == grip for x in rows), 'Wrong trial')
        require(all(x['drive_n'] == 0 for x in rows if x['brake']), 'Brake override failed')
        # Three-decimal analog CSV can round a live pedal below 0.0005 to zero.
        # Bound such rows by the actual shaft torque map. Pulse and digital
        # scenarios have exact zero on lift and must show zero drive force.
        upper = (7.5*500+2*9.5*635)*.97/.350*.0005*(.4+.6*.0005)
        lift = upper+.05 if baseline and name in ('pad', 'recover', 'advice') else 0.
        require(all(abs(x['drive_n']) <= lift for x in rows if not x['throttle']), 'Lift failed')
        walls = [x for x in events if x['event'] == 'wall']
        gap = min(x['edge_gap_m'] for x in rows)
        slip = max(x['slip_deg'] for x in rows)
        print(f' {name:8} gap {gap:6.2f} m   peak slip {slip:5.2f} deg   walls {len(walls)}')
        require(sum(x['event'] == 'reset' for x in events) == 1, 'Unexpected mid-run reset')
        if name in ('late', 'wall'):
            require(len(walls) == 1 and walls[0]['hits'] == rows[0]['hits']+1, 'Missing manual wall event')
            require(gap < 0 and not rows[-1]['valid'], 'Expected off-road event')
            if not baseline:
                require(abs(walls[0]['impact_x_m']) > 300, 'Missing contact point')
            if name == 'late':
                require(any(x['brake'] and x['command'] and x['throttle'] for x in rows), 'Missing combined demand')
            continue
        if not baseline or name != 'pulse':
            require(gap > 0 and not walls and all(x['contacts'] == 4 and x['valid'] for x in rows),
                    f'{name} failed cleanliness gate')
        if name in ('keys', 'pad'):
            laps = [list(group) for _, group in groupby(rows, key=lambda x: x['laps'])]
            require(len(laps) == 3 and rows[-1]['laps']-rows[0]['laps'] == 2, 'Two laps required')
            for lap in laps[:2]:
                require({x['turn'] for x in lap} == set(range(1, 19)), 'Incomplete lap')
            if name == 'keys':
                require(all(x['command'] in (-1, 0, 1) and x['brake'] in (0, 1)
                            and x['throttle'] in (0, 1) for x in rows), 'Non-digital control')
        if name == 'advice':
            warn = next(x for x in rows if x['warning'])
            brake = next(x for x in rows if x['brake'])
            entry = next(x for x in rows if x['station_m'] >= 225)
            require(warn['turn'] == 1 and .47 < brake['time_s']-warn['time_s'] < .7,
                    'Unexpected reaction delay')
            require(entry['speed_kph'] < warn['target_kph']+3 and rows[-1]['station_m'] >= 345,
                    'Missed Abbey target or exit')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=int, nargs='?', default=1)
    parser.add_argument('--baseline', action='store_true')
    args = parser.parse_args()
    for case, hz, grip in cases:
        validate(root/f'Saved/Manual/replay{1000*args.batch+case}.csv', hz, grip, args.baseline)
