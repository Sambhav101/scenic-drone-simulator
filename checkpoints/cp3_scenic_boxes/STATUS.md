# Checkpoint 3 (Scenic places boxes in the Mavic world): PASS

Run on 2026-11-21, Webots R2025a + Scenic 3.1.1, world `drone/worlds/city.wbt`, supervisor
`drone/controllers/scenic_supervisor`, check code `drone/scene_check.py`. Each run: Scenic samples
a scene (fixed seed 1), creates it in Webots, then the supervisor asks **Webots** for every
node's position, rotation and mesh size after one physics step and writes the comparison.

| Run (job in `jobs/`) | Scenario | Objects | Max position difference | Max yaw difference | Max size difference |
|---|---|---|---|---|---|
| `three_boxes` | `drone/three_boxes.scenic` | 3 boxes + drone | 0.0006 m (the drone, see below); boxes 0 | 0 | 1e-8 m |
| `three_boxes_drop` | same, `dropTest` | 3 boxes + drone above box 0 | 0.0006 m (drone); boxes 0 | 0 | 1e-8 m |
| `city_6` | `city_drone.scenic`, 6 buildings | 6 buildings + balcony + drone | 0.0006 m (drone); boxes 0 | 0 | 1e-8 m |

Evidence per run in `evidence/<run>/`: `scene.json` (what Scenic sampled), `readback.json`
(what Webots reported, side by side), `drone_trace.csv`, and `screenshot.jpg` for `three_boxes`
and `city_6` (rendering works with `WEBOTS_EXTRA_FLAGS="--minimize"`, i.e. without `--no-rendering`).

Answers to the checkpoint questions:

- **Are the boxes really created, with the right size / pose / rotation?** Yes. Each is a node
  `SCENIC_ADHOC_n` of type `ScenicObject`; Webots' position and yaw equal Scenic's exactly, and
  the mesh file each node points at has Scenic's width x length x height (difference 1e-8 m,
  the precision of the .obj text). Both screenshots show the boxes; the city one shows the
  balcony slab on the side of the tall building.
- **Does the drone sit at the sampled start?** Yes: position equal to Scenic's except 0.6 mm
  lower in z (it has fallen for one 8 ms step: Scenic places it at z = 0.100 m, the Mavic rests
  at 0.066 m), yaw equal.
- **Do collisions exist?** Yes. Drop test: drone placed 1 m above the roof of box 0 with no
  controller. Roof at z = 13.376 m; the drone hit at t = 0.456 s and came to rest at
  z = 13.442 m = roof + 0.066 m (the same resting height as on the floor). It did not fall
  through. While it bounced, Webots reported 8-12 contact points, all lying on box 0
  (distance 0.0 m to the box computed from scene.json).
- **Coordinate system?** The world has no `coordinateSystem` field, so Webots uses its default
  ENU (x east, y north, z up); Scenic's interface read back "ENU" (`world_coordinate_system` in
  readback.json). Same as Scenic, no conversion.
- **Ground big enough?** Floor is 400 m x 400 m, centred on the origin; the block is 100 m x 100 m.

Things to know:

- **The size check is not a measurement of the solid.** "Size" is read from the mesh file the
  Webots node uses, which Scenic wrote. Physical confirmation exists only for the roof height
  of one box (drop test) and, by eye, from the screenshots. Wall positions were not probed.
- **Asked before the first physics step, Webots reports the last-created node at (0, 0, 0)**
  with rotation 0 (first attempt; PROBLEMS.md "Drone sim"). After one step it is correct, so
  the check reads back after one step.
- **Contact points disappear once the drone lies still** (0 contact points from about 3.9 s
  on, though it is resting on the roof). A touch is visible when it happens, not for as long
  as it lasts.
- **Scenic's `color` property does nothing here**: the `ScenicObject` PROTO has no colour field,
  all boxes are the same grey. The draft's `color` lines were removed from `city_drone.scenic`.
- The drone's Scenic box is 1/2 m square, so its heading does not matter for placement.
  Webots turns the Mavic by the sampled yaw; its nose then points along Webots +x turned by
  that angle (Scenic calls +y "forward"; irrelevant for a square footprint).
- First load of `city.wbt` had no failed downloads (assets were already cached).

Re-run (about 10 s each; Webots quits by itself):

    C=checkpoints/cp3_scenic_boxes
    DRONE_JOB_FILE=$PWD/$C/jobs/three_boxes_drop.json tools/run_webots.sh drone/worlds/city.wbt 120 $C/logs/three_boxes_drop
    WEBOTS_EXTRA_FLAGS="--minimize" DRONE_JOB_FILE=$PWD/$C/jobs/three_boxes.json tools/run_webots.sh drone/worlds/city.wbt 120 $C/logs/three_boxes
    WEBOTS_EXTRA_FLAGS="--minimize" DRONE_JOB_FILE=$PWD/$C/jobs/city.json tools/run_webots.sh drone/worlds/city.wbt 120 $C/logs/city_6
