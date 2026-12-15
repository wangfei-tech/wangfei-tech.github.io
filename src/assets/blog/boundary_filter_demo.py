#!/usr/bin/env python3
"""Illustrative edge trimming; optional real ceiling/floor TXT input."""
import argparse
from pathlib import Path
import matplotlib.pyplot as plt


def read_boundary(path):
    c, f = {}, {}
    if path is None:
        for x in range(92, 130):
            c[x] = 20 if x <= 125 else {126: 24, 127: 36, 128: 48, 129: 60}[x]
            f[x] = {92: 44, 93: 58, 94: 72}.get(x, 78)
        return c, f
    for n, line in enumerate(path.read_text().splitlines(), 1):
        if not line.strip():
            continue
        kind, x, y = line.split()
        x, y = int(x), int(y)
        if kind not in ('ceiling', 'floor'):
            raise ValueError(f'Line {n}: invalid boundary type')
        d = c if kind == 'ceiling' else f
        if x in d and d[x] != y:
            raise ValueError(f'Line {n}: multiple Y values at X={x}')
        d[x] = y
    return c, f


def trim(c, f, threshold, count, min_width):
    xs = sorted(c.keys() & f.keys())
    if count < 1 or min_width < 1 or threshold <= 0:
        raise ValueError('Parameters must be positive')
    if len(xs) < count + 1 or any(b-a != 1 for a, b in zip(xs, xs[1:])):
        return None
    slopes = [max(abs(c[b]-c[a]), abs(f[b]-f[a])) for a, b in zip(xs, xs[1:])]
    stable = [s <= threshold for s in slopes]
    starts = [i for i in range(len(stable)-count+1) if all(stable[i:i+count])]
    if not starts:
        return None
    l, r = starts[0], starts[-1]+count
    if xs[r]-xs[l] < min_width or any(c[x] >= f[x] for x in xs[l:r+1]):
        return None
    return xs[l], xs[r]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input', type=Path)
    p.add_argument('--slope', type=float, default=2)
    p.add_argument('--count', type=int, default=3)
    p.add_argument('--min-width', type=int, default=13)
    p.add_argument('--output', type=Path, default=Path('boundary_filter.png'))
    p.add_argument('--show', action='store_true')
    a = p.parse_args()
    c, f = read_boundary(a.input)
    result = trim(c, f, a.slope, a.count, a.min_width)
    fig, ax = plt.subplots(figsize=(9, 5))
    for name, points in [('Ceiling', c), ('Floor', f)]:
        xs = sorted(points)
        ax.plot(xs, [points[x] for x in xs], '.-', label=name)
    if result:
        l, r = result
        xs = list(range(l, r+1))
        ax.fill_between(xs, [c[x] for x in xs], [f[x] for x in xs], alpha=.2, label='Retained region')
        for x in result:
            ax.axvline(x, linestyle='--')
        print(f'Retained X: [{l}, {r}], span={r-l} pixels')
    else:
        print('No valid trim; original cell retained')
    ax.invert_yaxis()
    ax.set(xlabel='X (pixel)', ylabel='Y (pixel)', title='Boundary refinement: ' + ('illustrative data' if a.input is None else a.input.name))
    ax.legend()
    ax.grid(alpha=.25)
    fig.tight_layout()
    a.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(a.output, dpi=150)
    if a.show:
        plt.show()
    plt.close(fig)


if __name__ == '__main__':
    main()
