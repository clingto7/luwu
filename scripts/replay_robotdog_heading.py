#!/usr/bin/env python3
"""Compare causal smoothers on captured yaw. Never connects to hardware.

Metrics quantify changes to observations, not accuracy against ground truth.
"""
import argparse
import json
import statistics
from pathlib import Path

from robotdog_heading_filter import HeadingFilter


def replay(directory):
    rows = [json.loads(line) for line in (directory / 'motion.jsonl').read_text().splitlines()
            if line.startswith('{')]
    events = {r['event']: r for r in rows if r['event'] != 'yaw'}
    start = events['motion_start']['time_ns'] / 1e9
    stop = events['stop_sent']['time_ns'] / 1e9
    yaw = [(r['response_ns']/1e9, r['yaw_deg']) for r in rows if r['event'] == 'yaw']
    variants = {'raw': (1, 0), 'ema80': (1, .08), 'median3': (3, 0), 'median3_ema80': (3, .08)}
    series = {}
    for name, (window, tau) in variants.items():
        smoother = HeadingFilter(window, tau)
        values = [(t, smoother.update(t, v)) for t, v in yaw]
        baseline = statistics.median(v for t, v in values if t < start)
        series[name] = [(t, v-baseline) for t, v in values]
    raw = series['raw']
    target = statistics.median(v for t, v in raw if t > stop+3)
    sign = 1 if target >= 0 else -1

    def crossing(values, fraction):
        # First sustained crossing for three samples avoids counting single spikes.
        for i in range(len(values)-2):
            if values[i][0] >= start and all(sign*v >= abs(target)*fraction for t, v in values[i:i+3]):
                return values[i][0]-start
        return None

    raw90 = crossing(raw, .9)
    result = {'capture': str(directory), 'reference': 'raw yaw final-second median, NOT ground truth',
              'raw_final_delta_deg': target, 'variants': {}}
    for name, values in series.items():
        moving = [(t, v) for t, v in values if start <= t <= stop+1]
        changes = [sign*(b[1]-a[1]) for a, b in zip(moving, moving[1:])]
        t90 = crossing(values, .9)
        result['variants'][name] = {
            'largest_reverse_step_deg': round(max([0]+[-x for x in changes]), 4),
            'total_reverse_travel_deg': round(sum(-x for x in changes if x < 0), 4),
            'largest_step_deg': round(max(abs(x) for x in changes), 4),
            't90_s': None if t90 is None else round(t90, 4),
            'added_t90_vs_raw_s': None if t90 is None or raw90 is None else round(t90-raw90, 4),
            'final_delta_deg': round(statistics.median(v for t, v in values if t > stop+3), 4),
        }
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('captures', type=Path, nargs='+')
    for path in parser.parse_args().captures:
        print(json.dumps(replay(path), ensure_ascii=False, indent=2))
