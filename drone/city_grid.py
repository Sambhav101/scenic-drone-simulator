"""A street grid of city blocks for the person-following study (used by tracking_city_grid.scenic).

One generator covers every scene family of the study: each block of a 3 x 3 grid is a high-rise,
mid-rise or low-rise district, building margins set how dense it is, and street widths vary, so a
single scene can hold a dense downtown, a sparse low-rise quarter and a narrow street side by side.

The layout is a pure function of uniform random numbers in [0, 1) (the scenario draws them as Scenic
Ranges, so Scenic's seeding makes every scene reproducible; tests call the same function with plain
numbers):

    street_widths      two vertical and two horizontal streets, STREET_WIDTH_M each
    alley_u            three numbers per block: is there an alley, which way does it run, how wide
    p_high, p_low      share of high-rise and low-rise blocks in this city (the rest is mid-rise)
    block_u            one number per block (row-major): which district it is
    building_u         five numbers per building: four setbacks (left, right, bottom, top) and a height

Plan (all axis-aligned, metres, origin at the city centre, x east, y north):

    +-----------------------------+   RING_M of free ground all round the city
    |  block  | street | block ...|   BLOCKS x BLOCKS blocks, equal size, separated by streets
    |  4 lots                     |   every block holds LOTS x LOTS lots, one building each,
    |                             |   set back from its lot edges by the district's setback; a block may have
                                      an alley through its middle (ALLEY_WIDTH_M): the lots on its two sides
                                      then reach the alley edge with no setback, so the alley is exactly that wide

Nothing here depends on Scenic or Webots.
"""

CITY_SIZE_M = 160.0
RING_M = 5.0
BLOCKS = 3                     # blocks along each axis
LOTS = 2                       # lots along each side of a block
# DESIGN CHOICE: 3.5-10 m streets. The drone keeps 1.5 m from walls, so at least 3 m is needed to enter a
# street; with the setbacks (at least 0.5 m on each side) every street gap is at least 4.5 m. Narrower
# passages were studied separately (report, "narrow road" family).
STREET_WIDTH_M = (3.5, 10.0)
# DESIGN CHOICE: a 2 m sidewalk runs along every block edge that faces a street. The lot setback is measured from
# the sidewalk's inner edge there, so a building is at least SIDEWALK_M + setback from the street. Alleys are shared
# surfaces without sidewalks (a 3 m alley has no room for one), so buildings still meet the alley edge.
SIDEWALK_M = 2.0
# DESIGN CHOICE: neighbouring lots in a block are joined (a 5 cm seam instead of the two setbacks) with probability
# JOIN_SHARE, so a block is a mix of terraces and free-standing buildings. One draw per pair of neighbours, so the
# building count stays fixed. The seam is not 0: Scenic counts flush faces as a collision and rejects the scene.
JOIN_SHARE = 0.4
JOIN_GAP_M = 0.05
# DESIGN CHOICE: setback = distance between a building and the edge of its lot; two unjoined neighbours in a block
# are 2 setbacks apart, so high-rise blocks are nearly closed walls (1-4 m gaps) and low-rise blocks are open.
# Heights follow the earlier families: low 3-7 m (below the 8 m follow height), the rest 10-45 m.
# DESIGN CHOICE: alleys 3-6 m wide between building faces, in about 60% of blocks. 3 m is the narrowest the drone can
# enter (1.5 m from each wall) and the person can walk 1 m from walls down 2 m, so the narrow end tests the drone's
# planner without being impossible for the person.
ALLEY_WIDTH_M = (3.0, 6.0)
ALLEY_SHARE = 0.6
DISTRICTS = {
    "high": {"setback_m": (0.5, 2.0), "height_m": (22.0, 45.0)},
    "mid": {"setback_m": (1.0, 4.0), "height_m": (10.0, 22.0)},
    "low": {"setback_m": (2.5, 7.0), "height_m": (3.0, 7.0)},
}
DISTRICT_NAMES = tuple(DISTRICTS)
BUILDINGS = (BLOCKS * LOTS) ** 2
NUMBERS_PER_BUILDING = 5
NUMBERS_PER_ALLEY = 3
# Walk settings every walk in this city needs (the walk's default block is 100 m across).
WALK_SETTINGS = {"block_half_m": CITY_SIZE_M / 2}


def lerp(low_high, u):
    low, high = low_high
    return low + u * (high - low)


def district_of(u, p_high, p_low):
    """'high' for the first p_high share of u in [0, 1), then 'low' for the next p_low, the rest 'mid'."""
    if u < p_high:
        return "high"
    return "low" if u < p_high + p_low else "mid"


def axis_layout(widths, size=CITY_SIZE_M, ring=RING_M, blocks=BLOCKS):
    """([(start, end) of each block], [centre of each street]) along one axis."""
    block = (size - 2 * ring - sum(widths)) / blocks
    spans, centres, position = [], [], -size / 2 + ring
    for k in range(blocks):
        spans.append((position, position + block))
        position += block
        if k < blocks - 1:
            centres.append(position + widths[k] / 2)
            position += widths[k]
    return spans, centres


def lot_spans(start, end, alley_width):
    """The two lots along one block side as ((start, end), (start, end)), split at the middle or by an alley."""
    middle = (start + end) / 2
    half_gap = alley_width / 2
    return (start, middle - half_gap), (middle + half_gap, end)


def city_plan(widths_x, widths_y, p_high, p_low, block_u, building_u, alley_u):
    """The whole city: {"buildings": [(x, y, width, length, height)], "blocks": [...], "streets_x", "streets_y"}.

    widths_x / widths_y: the street widths in [0, 1) (scaled to STREET_WIDTH_M here), one per street.
    alley_u: per block (presence, direction, width); presence < ALLEY_SHARE means the block has an alley,
    direction < 0.5 an alley along y (splitting the block in x), else along x.
    Buildings are listed block by block (row-major, y first), lot by lot.
    """
    wx = [lerp(STREET_WIDTH_M, u) for u in widths_x]
    wy = [lerp(STREET_WIDTH_M, u) for u in widths_y]
    spans_x, centres_x = axis_layout(wx)
    spans_y, centres_y = axis_layout(wy)
    buildings, blocks, number = [], [], 0
    for j, (y0, y1) in enumerate(spans_y):
        for i, (x0, x1) in enumerate(spans_x):
            index = j * BLOCKS + i
            district = district_of(block_u[index], p_high, p_low)
            present, direction, width = alley_u[index * NUMBERS_PER_ALLEY:(index + 1) * NUMBERS_PER_ALLEY]
            alley = None
            if present < ALLEY_SHARE:
                alley = {"axis": "y" if direction < 0.5 else "x", "width": lerp(ALLEY_WIDTH_M, width)}
            blocks.append({"x0": x0, "x1": x1, "y0": y0, "y1": y1, "district": district, "alley": alley})
            rules = DISTRICTS[district]
            across_x = alley["width"] if alley and alley["axis"] == "y" else 0.0      # gap between the two lot columns
            across_y = alley["width"] if alley and alley["axis"] == "x" else 0.0
            first = index * LOTS ** 2           # lots are numbered row by row, so lot (row b, column a) is first + b * LOTS + a
            # the draw of one lot of each pair decides whether the pair is joined: the setback draw facing its neighbour
            joined_x = [building_u[(first + b * LOTS) * NUMBERS_PER_BUILDING + 1] < JOIN_SHARE for b in range(LOTS)]
            joined_y = [building_u[(first + a) * NUMBERS_PER_BUILDING + 3] < JOIN_SHARE for a in range(LOTS)]
            for b, (ly0, ly1) in enumerate(lot_spans(y0, y1, across_y)):
                for a, (lx0, lx1) in enumerate(lot_spans(x0, x1, across_x)):
                    left, right, bottom, top, height = building_u[number * NUMBERS_PER_BUILDING:(number + 1) * NUMBERS_PER_BUILDING]
                    left, right, bottom, top = (lerp(rules["setback_m"], u) for u in (left, right, bottom, top))
                    if across_x:        # the side facing the alley: no setback (the alley is the gap)
                        left, right = (left, 0.0) if a == 0 else (0.0, right)
                    elif joined_x[b]:   # the side facing a joined neighbour: half the seam each
                        left, right = (left, JOIN_GAP_M / 2) if a == 0 else (JOIN_GAP_M / 2, right)
                    if across_y:
                        bottom, top = (bottom, 0.0) if b == 0 else (0.0, top)
                    elif joined_y[a]:
                        bottom, top = (bottom, JOIN_GAP_M / 2) if b == 0 else (JOIN_GAP_M / 2, top)
                    # the lot sides on the block edge face a street: the sidewalk lies between
                    if a == 0:
                        left += SIDEWALK_M
                    else:
                        right += SIDEWALK_M
                    if b == 0:
                        bottom += SIDEWALK_M
                    else:
                        top += SIDEWALK_M
                    xa, xb, ya, yb = lx0 + left, lx1 - right, ly0 + bottom, ly1 - top
                    buildings.append(((xa + xb) / 2, (ya + yb) / 2, xb - xa, yb - ya, lerp(rules["height_m"], height)))
                    number += 1
    return {"buildings": buildings, "blocks": blocks, "streets_x": centres_x, "streets_y": centres_y,
            "street_widths_x": wx, "street_widths_y": wy}


def street_point(plan, axis_u, street_u, along_u, margin_m=8.0, size=CITY_SIZE_M):
    """A point on the centre line of a street (the two inner streets and the ring road all round), as (x, y).

    axis_u < 0.5: a street running north-south (x fixed), else east-west. The point is at least margin_m
    from the city edge along the street. Used for the drone's start.
    """
    ring_centre = size / 2 - RING_M / 2
    vertical = [-ring_centre, *plan["streets_x"], ring_centre]
    horizontal = [-ring_centre, *plan["streets_y"], ring_centre]
    along = lerp((-size / 2 + margin_m, size / 2 - margin_m), along_u)
    if axis_u < 0.5:
        return vertical[min(int(street_u * len(vertical)), len(vertical) - 1)], along
    return along, horizontal[min(int(street_u * len(horizontal)), len(horizontal) - 1)]


def ground_slabs(plan):
    """What to draw on the ground (picture only): [(centre x, centre y, size x, size y, kind)], bottom layer first:
    one slab per block in the sidewalk colour (kind "sidewalk"), the same slab shrunk by SIDEWALK_M on every side in
    the block's district colour, then one per alley (kind "alley", over both)."""
    slabs = [((b["x0"] + b["x1"]) / 2, (b["y0"] + b["y1"]) / 2, b["x1"] - b["x0"], b["y1"] - b["y0"], "sidewalk")
             for b in plan["blocks"]]
    slabs += [((b["x0"] + b["x1"]) / 2, (b["y0"] + b["y1"]) / 2, b["x1"] - b["x0"] - 2 * SIDEWALK_M,
               b["y1"] - b["y0"] - 2 * SIDEWALK_M, b["district"]) for b in plan["blocks"]]
    for b in plan["blocks"]:
        if b["alley"]:
            width = b["alley"]["width"]
            along_y = b["alley"]["axis"] == "y"
            slabs.append(((b["x0"] + b["x1"]) / 2, (b["y0"] + b["y1"]) / 2, width if along_y else b["x1"] - b["x0"],
                          b["y1"] - b["y0"] if along_y else width, "alley"))
    return slabs


def summary(plan):
    """JSON-ready description of the city for scene.json (no building list: that is in obstacles)."""
    return {"blocks": plan["blocks"], "streets_x": plan["streets_x"], "streets_y": plan["streets_y"],
            "street_widths_x": plan["street_widths_x"], "street_widths_y": plan["street_widths_y"],
            "districts": {name: sum(1 for b in plan["blocks"] if b["district"] == name) for name in DISTRICT_NAMES},
            "alleys": sum(1 for b in plan["blocks"] if b["alley"]),
            "city_size_m": CITY_SIZE_M}
