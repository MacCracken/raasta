"""The golden module `query` (query.rs): several searches of one `GridPathQuery`, one after the other.

What a record has been used for changes nothing, so every path is that of the model's `find_path` (model/grid.py), as 1.1.0's own test
`query_matches_regular` wants it. A row is a list of searches, each its map as `grid_search` writes it and the two ends; the record is made for
the first map. The searches of a row go over the same map, over others of its sides, and over smaller and larger ones, and some find nothing.
"""
import random

import golden as G

from .grid_search import cases, cells, map_tokens, of_rows, open_map, path_token, rooms


def emit():
    from sweeps.grid import some_cell
    m = G.Module("query")
    rng = random.Random(1996)
    found = [c for c in cases(random.Random(4)) if c[0].width * c[0].height <= 400]
    parted = open_map(10, 10)
    parted.fill_rect(5, 0, 5, 9, False)
    ten, two, four = open_map(10, 10), open_map(2, 1), open_map(2, 2)
    rows = [[(ten, (0, 0), (9, 9)), (ten, (0, 0), (5, 5))], [(parted, (0, 0), (9, 9)), (parted, (0, 0), (4, 9)), (ten, (0, 0), (9, 9))],
            [(two, (0, 0), (1, 0)), (four, (0, 0), (1, 1)), (two, (0, 0), (1, 0))], [(ten, (5, 5), (5, 5)), (ten, (5, 5), (5, 6))],
            [(open_map(20, 20), (0, 0), (i, i)) for i in range(4)], [(open_map(0, 0), (0, 0), (0, 0)), (four, (1, 1), (0, 0))]]
    road = of_rows("rrrrr", ".....", ".....", costs={"r": .1}, diagonal=False)
    rows += [[(road, (0, 1), (4, 1)), (road, (4, 1), (0, 1))], [(road, (0, 1), (4, 1)), (open_map(5, 3), (0, 1), (4, 1)), (road, (0, 2), (4, 2))]]
    for k in range(150):
        row = [rng.choice(found) for _ in range(rng.randint(2, 4))]
        if k % 3 == 0:                                          # one map, several pairs of ends
            g = next((c[0] for c in row if c[0].costs), ten)
            row = [(g, some_cell(rng, g), some_cell(rng, g)) for _ in row]
        elif k % 3 == 1:                                        # maps of the same sides
            w, h = rng.randint(3, 16), rng.randint(3, 16)
            row = [(g, some_cell(rng, g), some_cell(rng, g)) for g in (rooms(rng, w, h) for _ in row)]
        rows.append(row)
    for row in rows:
        m.row("GridPathQuery::find_path", "S", [t for g, a, b in row for t in map_tokens(g) + cells(a, b)], [path_token(g.find_path(a, b)) for g, a, b in row])
    return m
