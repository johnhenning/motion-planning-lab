from motion_planning_lab import astar


def main() -> None:
    # Occupied square cell centres in metres, with probabilities from a thresholded map.
    path = astar((0.9, 0.0), (9.1, 0.0), [(5.1, 0.0, 0.95)], margin=0.1)
    assert path
    print(path)


if __name__ == "__main__":
    main()
