# Group 2 • ARGoS 3 mineral foraging

This Linux project ports the six-robot, empty-base version to ARGoS 3. It uses the built-in e-puck entity, differential steering, positioning, dynamics2d, and an ARGoS C++ loop-functions plugin. The original Python planner runs as a local subprocess started by that plugin. Webots is unnecessary.

## Run from the extracted Argos_Group2 directory

Install ARGoS 3 with simulator headers, pkg-config metadata, e-puck, generic robot and dynamics2d plugins. The visual run also needs Qt-OpenGL and floor texture support. Use Linux, or a Linux environment with working graphical display and OpenGL. Other requirements are g++ with C++17 support, GNU Make, pkg-config and Python 3.10 or newer. The planner uses the standard library. On Ubuntu the compiler prerequisites can be installed with `sudo apt install build-essential pkg-config python3`. Install the simulator separately using its upstream instructions.

    argos3 -q e-puck
    pkg-config --modversion argos3_simulator
    make
    make smoke
    make run

The smoke test runs three completed grid rounds without the GUI. In the visual run press Play or Fast Forward. The real e-puck bodies appear tiny on a 50 m floor. Green circles indicate the latest completed robot positions, orange indicates cargo, black dots are minerals, and the red disk is the depot. The console reports delivery progress. One grid round can require many physics updates. A full 6,411-round physical run can be long. Use the smoke test for setup and a limited run for a short demo.

    GROUP2_STEPS=300 make run
    make headless
    GROUP2_SEED=11 argos3 -c experiments/triangle.argos
    argos3 -c experiments/rectangle.argos

Run all commands at the project root. The default seed is 7. Each trial stops at 15 deliveries or 12,000 completed rounds. Repeating an identical configuration replaces that run's CSV. The plugin writes results/argos_LAYOUT_SEED_LIMIT.csv with completed step, simulation clock, cumulative deliveries and uploads, mineral and cargo bit masks, and six measured x/y positions in meters. Bit 0 corresponds to the first mineral or robot. Each row describes the state after all scheduled movements in that round arrive. A steering timeout raises an error and leaves the completed rows for diagnosis.

## How the port works

- src/experiment.cpp registers the e-puck controller and simulator loop functions. Each controller reads its own pose and drives real simulated wheels. The simulator handles local grid sensing and dispatch. The controller service and loop functions share an internal engine interface. Robots exchange observations only through uploads at the depot.
- src/bridge.hpp starts planner/service.py using a local socket pair. It sends six measured positions after each movement batch. Python returns the next batch of collision-aware waypoints. The C++ wheel law uses centimeters per second. Each run starts a fresh planner and depot. Reset shuts down the old worker and opens a new log.
- planner/model.py retains the original frontier search, eight-neighbor sensing, 50-location trail and server-side breadth-first routing. A robot retraces its recent exploration until it reaches a known connection home. The server reserves frontiers and updates the graph only at depot arrivals. A robot carries at most one mineral.
- planner/scene.py holds the map coordinates. generate.py creates static collision boxes from exactly the 1 m cells blocked by the planner. Angled edges appear stair-stepped. The reference drawing is supplied as reference.png. All six robots start at the empty base. Fifteen discrete minerals are collectible. The rectangle and triangle worlds are separate comparison tests.
- planner/motion.py schedules nonoverlapping movement regions and plans short local detours around parked robots. The simulator provides accurate poses and cell observations. Infrared noise and localization error are outside this model.

## Verification

    make test
    python3 evaluate.py
    python3 check_motion.py

The first command builds a standalone C++ test, checks all six XML configurations against the planner geometry, and runs the live Python bridge and steering code through an ideal differential-drive model on all three seed-7 layouts. It also checks robot spacing. The second command runs ten seeds on each layout. The third checks the geometric waypoint plans. Run with assertions enabled.

The included results/drive_checks.txt records the ideal drive tests. The three CSVs trials.csv, checkpoints.csv and deliveries.csv describe grid-planner runs. They reproduce the previous base-start planner results. The reference seed-7 drive test delivered all 15 units in 6,411 rounds. The ARGoS SDK and executable were unavailable in the preparation environment, so compilation against its actual headers, physics, visualization, and the simulator smoke test remain unverified. Use make smoke on your installation before presenting the result as an ARGoS run.

If pkg-config cannot find a source installation, locate argos3_simulator.pc and add its parent directory to PKG_CONFIG_PATH. If ARGoS cannot find plugins, check the ARGoS plugin directory and the dynamic loader's search path. Regenerate experiments with python3 generate.py after editing scene coordinates, then run make again.

Upstream resources: https://github.com/ilpincy/argos3 and https://github.com/ilpincy/argos3-examples
