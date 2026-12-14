"""Generate a warehouse crop and two straight paths for the MPPI replay."""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "studies/footprint-collision"))
from run import warehouse_crop


WIDTH, HEIGHT, RESOLUTION = 300, 500, 0.1
PATH_STEPS, REAR, FRONT, SIDE = 80, 17, 25, 9


def paths(cells):
    stride = WIDTH + 1
    integral = [0] * (stride * (HEIGHT + 1))
    for y in range(HEIGHT):
        row = 0
        for x in range(WIDTH):
            row += bool(cells[y * WIDTH + x])
            integral[(y + 1) * stride + x + 1] = integral[y * stride + x + 1] + row

    def occupied(x0, y0, x1, y1):
        a, b = y0 * stride, y1 * stride
        return integral[b + x1] - integral[b + x0] - integral[a + x1] + integral[a + x0]

    candidates = []
    for axis in (0, 1):
        def blocked(along, side, half_width):
            lo, hi = along - REAR, along + PATH_STEPS + FRONT
            left, right = side - half_width, side + half_width + 1
            if axis == 0:
                return occupied(lo, left, hi, right)
            return occupied(left, lo, right, hi)

        length, width = (WIDTH, HEIGHT) if axis == 0 else (HEIGHT, WIDTH)
        for along in range(REAR + 1, length - PATH_STEPS - FRONT - 1, 4):
            for side in range(27, width - 27, 2):
                if blocked(along, side, SIDE):
                    continue
                clearance = next((h for h in range(SIDE + 1, 27) if blocked(along, side, h)), 27)
                x, y = (along, side) if axis == 0 else (side, along)
                candidates.append((clearance, axis, x, y))
    if not candidates:
        raise ValueError("no straight path found for the long footprint")
    near = min(candidates)
    open_path = max(candidates)
    if near[0] == open_path[0]:
        raise ValueError("expected paths with different shelf clearances")
    return [open_path, near]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("warehouse_pgm", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    data = warehouse_crop(args.warehouse_pgm, WIDTH, HEIGHT, RESOLUTION)
    routes = paths(data)
    (args.output / "warehouse.raw").write_bytes(data)
    (args.output / "warehouse-routes.txt").write_text("".join(
        f"{(x + .5) * RESOLUTION:.2f} {(y + .5) * RESOLUTION:.2f} {axis} {clearance}\n"
        for clearance, axis, x, y in routes
    ))
