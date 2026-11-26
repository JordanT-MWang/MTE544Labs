"""Launch the existing decision maker and time its A* search calls."""
import argparse
import csv
import sys
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--heuristic', required=True, choices=('manhattan', 'euclidean'))
    parser.add_argument('--trial', required=True, help='Unique trial folder name')
    args = parser.parse_args()
    if Path(args.trial).name != args.trial or args.trial in ('.', '..'):
        parser.error('Use a simple trial name, e.g. goal1_euclidean')

    import a_star
    import planner
    import decisions

    # The existing search reads this module-level heuristic setting.
    a_star.HEURISTIC = args.heuristic
    original_search = a_star.search
    folder = Path('lab4_results') / args.trial
    folder.mkdir(parents=True, exist_ok=True)
    filename = folder / 'astar.csv'
    if filename.exists():
        parser.error(f'{filename} already exists; choose a new trial name')
    fields = ['heuristic', 'start_col', 'start_row', 'goal_col', 'goal_row',
              'search_seconds', 'waypoints', 'reached_goal_cell', 'status']
    with filename.open('x', newline='') as f:
        csv.DictWriter(f, fieldnames=fields).writeheader()

    def timed_search(maze, start, end):
        # Measure only the search, not map loading or robot travel.
        t0 = time.perf_counter()
        path = None
        status = 'error'
        try:
            path = original_search(maze, start, end)
            status = 'complete' if path and tuple(path[-1]) == tuple(end) else 'no_complete_path'
            return path
        finally:
            elapsed = time.perf_counter() - t0
            with filename.open('a', newline='') as f:
                csv.DictWriter(f, fieldnames=fields).writerow(dict(
                    heuristic=args.heuristic, start_col=start[0], start_row=start[1],
                    goal_col=end[0], goal_row=end[1], search_seconds=elapsed,
                    waypoints=len(path) if path is not None else 0,
                    reached_goal_cell=int(status == 'complete'), status=status))
            print(f'A*: {args.heuristic}, {elapsed:.6f} s, {status}', flush=True)

    # planner.py imports search directly, so update both references.
    planner.search = timed_search
    a_star.search = timed_search
    print(f'Heuristic: {args.heuristic}; trial: {args.trial}', flush=True)
    # Keep the original decision maker and its controller settings unchanged.
    sys.argv = [sys.argv[0]]
    try:
        decisions.main(argparse.Namespace(motion='trajectory'))
    except KeyboardInterrupt:
        pass
    finally:
        a_star.search = original_search
        planner.search = original_search


if __name__ == '__main__':
    main()
