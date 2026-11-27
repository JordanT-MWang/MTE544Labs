"""Launch the existing decision maker and log A* timing, planned path, goal, and trajectory."""
import argparse
import csv
import sys
import time
from pathlib import Path


def write_xy_rows(filepath, rows, mode='w', write_header=True):
    with filepath.open(mode, newline='') as f:
        writer = csv.writer(f)
        if write_header:
            writer.writerow(['x', 'y'])
        writer.writerows(rows)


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

    # Hook decision_maker to log goal.csv, planned_path.csv, and trajectory.csv
    orig_design = decisions.decision_maker.designPathFor
    orig_timer = decisions.decision_maker.timerCallback
    traj_initialized = {'done': False}

    def logged_design(self, msg):
        orig_design(self, msg)
        if self.goal:
            write_xy_rows(folder / 'goal.csv', [[msg.pose.position.x, msg.pose.position.y]])
            if isinstance(self.goal, list):
                write_xy_rows(folder / 'planned_path.csv', [[p[0], p[1]] for p in self.goal])
            write_xy_rows(folder / 'trajectory.csv', [])
            traj_initialized['done'] = True

    def logged_timer(self):
        orig_timer(self)
        if traj_initialized['done'] and self.goal is not None and self.localizer.getPose() is not None:
            pose = self.localizer.getPose()
            write_xy_rows(folder / 'trajectory.csv', [[pose[0], pose[1]]], mode='a', write_header=False)

    decisions.decision_maker.designPathFor = logged_design
    decisions.decision_maker.timerCallback = logged_timer

    planner.search = timed_search
    a_star.search = timed_search
    print(f'Heuristic: {args.heuristic}; trial: {args.trial}', flush=True)
    sys.argv = [sys.argv[0]]
    try:
        decisions.main(argparse.Namespace(motion='trajectory'))
    except KeyboardInterrupt:
        pass
    finally:
        a_star.search = original_search
        planner.search = original_search
        decisions.decision_maker.designPathFor = orig_design
        decisions.decision_maker.timerCallback = orig_timer


if __name__ == '__main__':
    main()