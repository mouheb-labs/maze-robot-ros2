#!/usr/bin/env python3
"""Create a random maze as text: '#' is a wall, ' ' is free, 'S' is the start.

Usage: make_maze.py [cells] [seed] > maze.txt
"""
import random
import sys


def make_maze(cells, seed):
    rng = random.Random(seed)
    size = 2 * cells + 1
    grid = [['#'] * size for _ in range(size)]
    # Dig a path from cell to cell; go back when there is no new neighbour.
    stack = [(0, 0)]
    grid[1][1] = ' '
    while stack:
        x, y = stack[-1]
        free = [(dx, dy) for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))
                if 0 <= x + dx < cells and 0 <= y + dy < cells
                and grid[2 * (y + dy) + 1][2 * (x + dx) + 1] == '#']
        if not free:
            stack.pop()
            continue
        dx, dy = rng.choice(free)
        grid[2 * y + 1 + dy][2 * x + 1 + dx] = ' '
        grid[2 * (y + dy) + 1][2 * (x + dx) + 1] = ' '
        stack.append((x + dx, y + dy))
    grid[size - 2][1] = 'S'          # start: bottom-left
    grid[1][size - 1] = ' '          # exit: top-right
    return [''.join(row) for row in grid]


if __name__ == '__main__':
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    s = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    print('\n'.join(make_maze(n, s)))
