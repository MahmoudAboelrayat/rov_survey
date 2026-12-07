#!/usr/bin/env python3
"""Write a copy of a world file with randomly placed cylinder obstacles.

Obstacles are placed in a square area next to the start pose, at least `start_clearance`
metres ahead of the start x, and at least `min_dist` metres from each other.
Any existing <model name="obstacle_..."> in the input world is removed.

Example:
  ros2 run rov_survey random_obstacles.py --n 4 --seed 7
"""
import argparse
import math
import os
import random
import re
import sys

from ament_index_python.packages import get_package_share_directory

OBSTACLE = """    <model name="obstacle_{i}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          <material>
            <ambient>0.9 0.4 0.1 1</ambient>
            <diffuse>0.9 0.4 0.1 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
"""


def sample_positions(n, x_min, y_min, size, start_x, start_clearance, min_dist, rng, max_tries=10000):
    """Rejection sampling: n points in the square, x >= start_x + start_clearance,
    pairwise distance >= min_dist."""
    x_lo = max(x_min, start_x + start_clearance)
    x_hi = x_min + size
    y_lo, y_hi = y_min, y_min + size
    if x_lo >= x_hi:
        raise ValueError('start_clearance leaves no room in the square')
    pts = []
    for _ in range(max_tries):
        if len(pts) == n:
            break
        p = (rng.uniform(x_lo, x_hi), rng.uniform(y_lo, y_hi))
        if all(math.dist(p, q) >= min_dist for q in pts):
            pts.append(p)
    if len(pts) < n:
        raise RuntimeError(f'Could only place {len(pts)} of {n} obstacles '
                           f'with {min_dist} m spacing: lower --n or --min-dist')
    return pts


def main():
    try:
        default_dir = os.path.join(get_package_share_directory('rov_survey'), 'worlds')
    except Exception:
        default_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds')

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--input', default=os.path.join(default_dir, 'survey.world'))
    ap.add_argument('--output', default=os.path.join(default_dir, 'survey_random.world'))
    ap.add_argument('--n', type=int, default=4, help='number of obstacles')
    ap.add_argument('--size', type=float, default=6.5, help='side of the square area [m]')
    ap.add_argument('--x-min', type=float, default=0.0, help='square corner x (world) [m]')
    ap.add_argument('--y-min', type=float, default=0.0, help='square corner y (world) [m]')
    ap.add_argument('--start-x', type=float, default=0.0, help='robot start x [m]')
    ap.add_argument('--start-clearance', type=float, default=1.5,
                    help='obstacles at least this far ahead of the start x [m]')
    ap.add_argument('--min-dist', type=float, default=2.0, help='min distance between obstacles [m]')
    ap.add_argument('--radius', type=float, default=0.25)
    ap.add_argument('--length', type=float, default=10.0)
    ap.add_argument('--z', type=float, default=-5.0, help='cylinder centre z [m]')
    ap.add_argument('--seed', type=int, default=None, help='random seed (repeatable layouts)')
    args, _ = ap.parse_known_args()          # ignore --ros-args from ros2 run

    rng = random.Random(args.seed)
    pts = sample_positions(args.n, args.x_min, args.y_min, args.size, args.start_x,
                           args.start_clearance, args.min_dist, rng)

    with open(args.input) as f:
        world = f.read()
    world = re.sub(r'\s*<model name="obstacle_[^"]*">.*?</model>\n?', '\n', world, flags=re.S)
    models = ''.join(OBSTACLE.format(i=i + 1, x=x, y=y, z=args.z, r=args.radius, h=args.length)
                     for i, (x, y) in enumerate(pts))
    if '</world>' not in world:
        sys.exit(f'No </world> tag in {args.input}')
    world = world.replace('</world>', '\n' + models + '\n  </world>', 1)

    with open(args.output, 'w') as f:
        f.write(world)
    print(f'Wrote {args.output} with {len(pts)} obstacles (seed {args.seed}):')
    for i, (x, y) in enumerate(pts, 1):
        print(f'  obstacle_{i}: x={x:.2f}  y={y:.2f}')


if __name__ == '__main__':
    main()
