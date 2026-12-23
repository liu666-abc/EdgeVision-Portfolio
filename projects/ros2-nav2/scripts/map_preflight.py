"""Read-only preflight for this project's trinary P5 maps. Requires PyYAML."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import re

import yaml


def read_pgm(path):
    data = path.read_bytes()
    # Consume exactly one separator after maxval. A pixel may itself be whitespace.
    gap = rb'(?:\s+|#[^\n]*\n)+'
    match = re.match(gap.join([b'P5', rb'(\d+)', rb'(\d+)', b'255']) +
                     rb'(?:\r\n|[ \t\n\r])', data)
    if not match:
        raise ValueError('expected 8-bit P5 PGM with maxval 255')
    w, h = map(int, match.groups())
    pixels = data[match.end():]
    if not w or not h or w*h != len(pixels):
        raise ValueError('PGM dimensions do not match pixel count')
    return w, h, Counter(pixels)


def check(path, params):
    m = yaml.safe_load(path.read_text(encoding='utf8'))
    cfg = yaml.safe_load(params.read_text(encoding='utf8'))
    if m['mode'] != 'trinary' or m['negate'] != 0:
        raise ValueError('only trinary negate=0 maps supported')
    free, occupied = m['free_thresh'], m['occupied_thresh']
    if not 0 < free < occupied < 1:
        raise ValueError('invalid threshold order')
    if not math.isfinite(m['resolution']) or m['resolution'] <= 0:
        raise ValueError('invalid resolution')
    if len(m['origin']) != 3 or not all(map(math.isfinite, m['origin'])):
        raise ValueError('invalid origin')
    w, h, histogram = read_pgm(path.parent / m['image'])
    cost = cfg['global_costmap']['global_costmap']['ros__parameters']
    planner = cfg['planner_server']['ros__parameters']
    plugins = planner['planner_plugins']
    if not isinstance(plugins, list) or not plugins:
        raise ValueError('missing planner plugins')
    errors = []
    if cost['track_unknown_space'] is not True:
        errors.append('track_unknown_space must be true')
    for name in plugins:
        if planner[name]['allow_unknown'] is not False:
            errors.append(name + '.allow_unknown must be false')

    def classify(gray):
        value = (255-gray)/255
        if value > occupied:
            return 'occupied'
        return 'free' if value < free else 'unknown'

    counts = dict(free=0, occupied=0, unknown=0)
    for gray, number in histogram.items():
        counts[classify(gray)] += number
    for gray, expected in [(0, 'occupied'), (205, 'unknown'), (254, 'free')]:
        if histogram[gray] and classify(gray) != expected:
            errors.append(f'gray {gray}: expected {expected}, got {classify(gray)}')
    if not counts['free']:
        errors.append('no free cells')
    return dict(map=path.name, size=[w, h], histogram=dict(histogram),
                free_thresh=free, occupied_thresh=occupied, counts=counts,
                unknown_pct=round(100*counts['unknown']/(w*h), 3), errors=errors)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('map', type=Path)
    cli.add_argument('params', type=Path)
    args = cli.parse_args()
    try:
        result = check(args.map, args.params)
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
        print(json.dumps(dict(input_error=str(exc))))
        return 2
    print(json.dumps(result))
    return int(bool(result['errors']))


if __name__ == '__main__':
    raise SystemExit(main())
