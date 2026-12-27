# WonderDuck / Duck13

**A compact, expressive bipedal robotics prototype built around hobby servos, simulation and embedded electronics.**

![CAD render of the Duck13 prototype](duck13/renders/a1_hero.png)

Duck13 combines a 3D-printable mechanical design, MuJoCo reinforcement-learning experiments and ESP32 firmware for an interactive robotic companion. The project is an evolving prototype, not a finished consumer product.

## What is in the repository?

- **Mechanical design:** the current 13-servo model, custom enclosure, printable parts and assembly planning.
- **Simulation:** MuJoCo models, training scripts, learned policies and recorded walking, dancing and recovery demonstrations.
- **Embedded prototype:** firmware for the display/head and camera; full hardware integration is still in progress.
- **Manufacturing preparation:** oriented print files, assembly documentation and digital clearance and tolerance checks.

## Start here

| Resource | What it covers |
| --- | --- |
| [Duck13 design](duck13/README.md) | Current design, component provenance and simulation pipeline |
| [Print guide](PRINT_GUIDE.md) | Parts, print preparation and assembly documentation |
| [Walking simulation](duck13/renders/duck13_walk_final.mp4) | Recorded motion in simulation, not a physical robot |
| [Training code](duck13/train/) and [policies](duck13/policy/) | Learning experiments and model checkpoints |
| [Firmware](duck13/firmware/) | Embedded software for the prototype |
| [Older designs](duck16/) | Earlier iterations retained for reference |

## Current status

The December 2026 development notes record digital assembly and clearance checks, simulation training and a first ESP32 firmware flash. The final printed body and whole-robot hardware behavior are not yet validated. Simulation results should not be treated as real-world performance guarantees.

## Attribution and licensing

The design draws on Open Duck Mini v2. See the included [Apache-2.0 license](odm_source/LICENSE-Apache-2.0), [notice](odm_source/NOTICE.md) and the component-by-component attribution in [Duck13’s documentation](duck13/README.md). Upstream submodules retain their own licenses. There is no repository-wide license declared here; do not assume that all files are licensed under Apache-2.0.
