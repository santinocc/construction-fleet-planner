#!/usr/bin/env python3
"""Draw the side-by-side animation: each robot planned alone vs. CBS.

Usage:
  cfp_plan maps/site_doorway.txt --json plan.json
  python3 tools/animate.py plan.json docs/img/demo.gif [maps/site_doorway.txt]

Passing the site file as well lets the animation draw material stacks ('T')
apart from walls ('@'); the planner treats both as obstacles.

Needs Pillow (pip install pillow). Left panel: every robot follows its own
A* path and ignores the others; red rings mark collisions (two robots in one
cell, or two robots swapping cells in the same step). Right panel: the CBS
plan for the same robots, with no collisions.
"""
import json
import sys

from PIL import Image, ImageDraw, ImageFont

CELL = 30            # pixels per grid cell
SUBSTEPS = 5         # frames per time step, for smooth motion
FRAME_MS = 70
HOLD_FRAMES = 25     # pause on the final state before the GIF loops
PAD = 16
TITLE_H = 54

# Categorical palette (fixed order, see docs/05-benchmarks.md); each robot
# also carries its id as a label, so identity never relies on colour alone.
ROBOT_COLOURS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
BG = "#ffffff"
FREE = "#f4f4f2"
GRID = "#e2e2de"
WALL = "#55524d"
STACK = "#a8875a"   # material stacks ('T' on the map)
TEXT = "#191919"
MUTED = "#666666"
COLLISION = "#d62b2b"


def font(size, bold=False):
    names = ["DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"]
    for n in names:
        for d in ["/usr/share/fonts/truetype/dejavu/", ""]:
            try:
                return ImageFont.truetype(d + n, size)
            except OSError:
                pass
    return ImageFont.load_default()


def pos(path, t):
    """Cell at time t; a robot that has arrived stays on its goal."""
    return tuple(path[min(t, len(path) - 1)])


def collisions_at(paths, t):
    """Cells where robots collide during the step that ends at time t."""
    hits = set()
    for a in range(len(paths)):
        for b in range(a + 1, len(paths)):
            pa, pb = pos(paths[a], t), pos(paths[b], t)
            if pa == pb:
                hits.add(pa)
            elif t > 0 and pa == pos(paths[b], t - 1) and pb == pos(paths[a], t - 1):
                hits.add(pa)
                hits.add(pb)
    return hits


def total_collisions(paths):
    horizon = max(len(p) for p in paths)
    return sum(1 for t in range(horizon) for a in range(len(paths)) for b in range(a + 1, len(paths))
               if pos(paths[a], t) == pos(paths[b], t)
               or (t > 0 and pos(paths[a], t) == pos(paths[b], t - 1) and pos(paths[b], t) == pos(paths[a], t - 1)))


def read_stacks(site_file):
    """Cells drawn as 'T' in the site file's map block."""
    lines = open(site_file).read().splitlines()
    start = next(i for i, l in enumerate(lines) if l.strip() == "map") + 1
    size = next(l.split() for l in lines if l.startswith("size"))
    rows = lines[start:start + int(size[2])]
    return {(x, y) for y, row in enumerate(rows) for x, ch in enumerate(row) if ch == "T"}


def main():
    if len(sys.argv) not in (3, 4):
        sys.exit(__doc__)
    data = json.load(open(sys.argv[1]))
    w, h = data["width"], data["height"]
    obstacles = {tuple(o) for o in data["obstacles"]}
    ids = data["robots"]
    plans = [data["independent"], data["cbs"]]
    soc = [sum(len(p) - 1 for p in plan) for plan in plans]
    titles = [f"Each robot plans alone (A*)  |  {total_collisions(plans[0])} collisions, {soc[0]} steps",
              f"Conflict-Based Search  |  0 collisions, {soc[1]} steps"]
    horizon = max(len(p) for plan in plans for p in plan)

    panel_w, panel_h = w * CELL, h * CELL
    img_w = 2 * panel_w + 3 * PAD
    img_h = TITLE_H + panel_h + PAD + 22
    f_title, f_label, f_small = font(13, True), font(11, True), font(12)

    # Static background: both panels, walls, stacks, goal markers.
    base = Image.new("RGB", (img_w, img_h), BG)
    d = ImageDraw.Draw(base)
    stack_cells = read_stacks(sys.argv[3]) if len(sys.argv) == 4 else set()
    for k in range(2):
        ox, oy = PAD + k * (panel_w + PAD), TITLE_H
        d.text((ox, 12), titles[k], fill=TEXT, font=f_title)
        for y in range(h):
            for x in range(w):
                r = [ox + x * CELL, oy + y * CELL, ox + (x + 1) * CELL - 1, oy + (y + 1) * CELL - 1]
                fill = STACK if (x, y) in stack_cells else WALL if (x, y) in obstacles else FREE
                d.rectangle(r, fill=fill, outline=GRID if fill == FREE else None)
        for i, path in enumerate(plans[k]):
            gx, gy = path[-1]
            c = ROBOT_COLOURS[i % len(ROBOT_COLOURS)]
            d.rectangle([ox + gx * CELL + 5, oy + gy * CELL + 5, ox + (gx + 1) * CELL - 6, oy + (gy + 1) * CELL - 6],
                        outline=c, width=2)

    frames = []
    total = (horizon - 1) * SUBSTEPS + 1
    for f in range(total + HOLD_FRAMES):
        f = min(f, total - 1)
        t0, frac = divmod(f, SUBSTEPS)
        frac /= SUBSTEPS
        im = base.copy()
        d = ImageDraw.Draw(im)
        t_label = t0 + (1 if frac >= 0.5 else 0)
        d.text((PAD, TITLE_H - 20), f"t = {t_label}", fill=MUTED, font=f_small)
        for k in range(2):
            ox, oy = PAD + k * (panel_w + PAD), TITLE_H
            paths = plans[k]
            hits = collisions_at(paths, t_label) if k == 0 else set()
            for i, path in enumerate(paths):
                (ax, ay), (bx, by) = pos(path, t0), pos(path, t0 + 1)
                x = ax + (bx - ax) * frac
                y = ay + (by - ay) * frac
                cx, cy = ox + (x + 0.5) * CELL, oy + (y + 0.5) * CELL
                rad = CELL * 0.38
                d.ellipse([cx - rad, cy - rad, cx + rad, cy + rad], fill=ROBOT_COLOURS[i % len(ROBOT_COLOURS)],
                          outline=BG, width=2)
                label = ids[i].lstrip("r")
                tw = d.textlength(label, font=f_label)
                d.text((cx - tw / 2, cy - 7), label, fill="#ffffff", font=f_label)
            for (hx, hy) in hits:
                cx, cy = ox + (hx + 0.5) * CELL, oy + (hy + 0.5) * CELL
                d.ellipse([cx - CELL * 0.62, cy - CELL * 0.62, cx + CELL * 0.62, cy + CELL * 0.62],
                          outline=COLLISION, width=3)
        d.text((PAD, img_h - 20), "Squares: goals. Dark cells: walls. Brown cells: material stacks. "
               "Red ring: collision.", fill=MUTED, font=f_small)
        frames.append(im.convert("P", palette=Image.ADAPTIVE, colors=64))

    frames[0].save(sys.argv[2], save_all=True, append_images=frames[1:], duration=FRAME_MS, loop=0,
                   optimize=True)
    print(f"wrote {sys.argv[2]}: {len(frames)} frames, {img_w}x{img_h}")


if __name__ == "__main__":
    main()
