# Group 2 — ARGoS 3 mineral foraging

## Run on the Ubuntu VM

Extract into a fresh directory. Open a terminal inside Argos_Group2, where the Makefile is located. Close the previous simulation before starting the updated worker.

    argos3 -c experiments/reference.argos

Press Play or Fast Forward. The first launch starts all 20 e-pucks tightly together at the empty red depot. Green markers spread out as they leave. Orange means carrying a mineral. Black dots on the map are available minerals, and dots at the depot show deliveries. The first log line should show 0/15. The display updates at completed grid steps. Several wheel batches can be needed for one step.

The included Linux plugin build/libgroup2.so is unchanged from the team's working VM version. Python 3 uses only the standard library. No rebuild is needed on that same installation. On another machine with incompatible libraries, install matching ARGoS 3 simulator headers, e-puck and generic robot plugins, pkg-config and g++ with C++17 support, then use make -B with the matching SDK. Keep a copy of the shipped plugin before rebuilding.

## Commands

    make smoke
    make run
    make headless
    GROUP2_STEPS=100 make run
    GROUP2_SEED=11 argos3 -c experiments/triangle.argos
    argos3 -c experiments/rectangle.argos

The smoke test runs three headless grid steps and checks the CSV. The default reference run uses seed 7 and stops at 15 deliveries or 12,000 grid steps. Each run writes results/argos_LAYOUT_SEED_LIMIT.csv, replacing any earlier log with that name. The CSV includes simulator ticks, completed grid steps, deliveries, uploads, ground and cargo masks, and measured robot positions. Robot IDs in the console and bit indices start at 0. The delivery report uses IDs starting at 1.

## What changed

- The old trails could omit the base and attach the previous cell's observations to the destination. The server could receive hundreds of uploads yet have no route out of the base. Each new exploration trail now starts at the base or a known reachable cell. The robot records the sensor mask at the actual visited cell, including pickup.
- Robots follow known routes to the edge of explored space, then search. They retain up to 50 local trail entries. On return they retrace their trail to a known cell and use breadth-first search (BFS) routes home. At the depot they upload observations and clear the local log. The server connects visited neighbors only through confirmed legal moves. BFS minimizes grid hops on this known graph. It does not guarantee the fastest possible collection time.
- The swarm retains randomized outward headings, wall following, rotating move priority, frontier reservations, and decaying trail weights. Successful trips reinforce paths more strongly. After delivery, 13 of the 20 robots prefer available frontiers within three cells on each axis of a reported pickup, while seven keep exploring broadly. This is site fidelity. Shared knowledge starts empty on each new run.
- The simulator handles physical traffic separately from search. Robots sense only adjacent cells for exploration. The service schedules compatible wheel paths together, uses local A* detours around parked robots, and checks measured arrivals before reporting progress. At the depot, the steering planner can use the clear ring of cells around the parking area. A blocked route or repeated missed target raises a worker error. Check the terminal and the last CSV row if a run ends early.
- The fixed 50 by 50 reference scene includes eight minerals inside the trap and seven outside. Rectangle and triangle are separate test scenes. The original map, C++ source, compiled plugin and contribution PDF are preserved.

## Verification

    python3 evaluate.py
    python3 tests/check_scenes.py
    python3 check_motion.py
    python3 tests/drive_check.py

The first command regenerates trials.csv, deliveries.csv and checkpoints.csv in results. All 30 planner runs delivered 15/15. The ten reference runs finished in 618–1,012 steps. For seed 7, two minerals arrived at step 31, the first trap mineral arrived at 306, and the last arrived at 618 with 123 uploads. The 50-entry trail limit held throughout.

The scene check verifies all six XML files. The motion check exercised 12,021 reference wheel paths at ideal endpoints. The drive check needs g++ and runs the Python worker with the C++ bridge and wheel law using an ideal differential-drive model. It strips simulator-specific hardware I/O in a temporary copy and checks pairwise spacing. See results/drive_checks.txt for seed 7 on all three maps. These tests do not simulate ARGoS contact physics. Run make smoke and then make run on the VM for actual ARGoS evidence. Physics ticks, planner steps and elapsed time are different measurements.
