"""Plot both Lab 4 heuristics on the saved, odometry-aligned occupancy map."""
import argparse
import csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image


def load_xy(filename):
    if not filename.exists():
        return np.empty((0, 2))
    with filename.open(newline='') as f:
        return np.array([(float(r['x']), float(r['y'])) for r in csv.DictReader(f)]).reshape(-1, 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', default='room.yaml')
    parser.add_argument('--results', default='lab4_results')
    parser.add_argument('--goals', nargs='+', default=['goal1', 'goal2'])
    args = parser.parse_args()
    yaml_path = Path(args.map)
    meta = yaml.safe_load(yaml_path.read_text())
    ox, oy, angle = meta['origin']
    if abs(angle) > 1e-8:
        parser.error('This plotter requires the aligned map with zero YAML rotation.')
    raw = np.array(Image.open(yaml_path.parent / meta['image']))
    h, w = raw.shape
    res = meta['resolution']
    root = Path(args.results)
    for goal in args.goals:
        fig, ax = plt.subplots(figsize=(9, 7))
        ax.imshow(raw, cmap='gray', vmin=0, vmax=255,
                  extent=[ox, ox+w*res, oy, oy+h*res], origin='upper', interpolation='nearest')
        plotted = False
        for method, color in [('euclidean', 'tab:blue'), ('manhattan', 'tab:orange')]:
            folder = root / f'{goal}_{method}'
            planned = load_xy(folder / 'planned_path.csv')
            actual = load_xy(folder / 'trajectory.csv')
            target = load_xy(folder / 'goal.csv')
            if not len(planned) and not len(actual):
                print(f'Missing data: {folder}')
                continue
            plotted = True
            if len(planned):
                ax.plot(*planned.T, color=color, lw=1.7, label=f'{method.title()} planned')
            if len(actual):
                ax.plot(*actual.T, color=color, ls='--', lw=1.4, label=f'{method.title()} actual')
                ax.scatter(*actual[0], marker='o', facecolors='none', edgecolors=color,
                           s=95, linewidths=2, label=f'{method.title()} start', zorder=5)
                ax.scatter(*actual[-1], marker='s', facecolors='none', edgecolors=color,
                           s=75, linewidths=2, label=f'{method.title()} end', zorder=5)
            if len(target):
                ax.scatter(*target[0], marker='*', c=color, edgecolors='black', s=135,
                           label=f'{method.title()} goal', zorder=6)
        if not plotted:
            plt.close(fig)
            continue
        ax.set(title=f'{goal.title()}: Manhattan and Euclidean path comparison',
               xlabel='X position (m)', ylabel='Y position (m)', aspect='equal')
        ax.grid(alpha=.35)
        ax.legend(loc='upper center', bbox_to_anchor=(.5, -.12), ncol=2, fontsize=8)
        fig.tight_layout()
        out = root / f'{goal}_comparison.png'
        fig.savefig(out, dpi=220, bbox_inches='tight')
        plt.close(fig)
        print(f'Saved {out}')


if __name__ == '__main__':
    main()
