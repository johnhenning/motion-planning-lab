from motion_planning_lab import astar, conservative_astar


def main() -> None:
    cells = [(5.9, y * 0.2, 0.73) for y in range(-2, 3)]
    start, goal = (0.9, 0.0), (9.1, 0.0)
    baseline = astar(start, goal, cells)
    candidate = conservative_astar(start, goal, cells, occlusion_depth=1.0)
    print(baseline, candidate)


if __name__ == "__main__":
    main()
