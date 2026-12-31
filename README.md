# carla-nmpc-expert

[SimLingo](https://github.com/RenzKa/simlingo), a vision-language driving model, driving
[Bench2Drive](https://github.com/Thinklab-SJTU/Bench2Drive) in CARLA through an urban nonlinear MPC in place of its
PID. SimLingo proposes the manoeuvre; the NMPC plans and drives it within explicit constraints, which act as a safety
filter.

<p align="center">
  <img src="docs/architecture.svg" width="100%" alt="SimLingo turns the camera image into a path and speeds; the middle layer turns CARLA's ground truth into a scene; the planner solves one NMPC per candidate manoeuvre in parallel and picks a plan; actuation turns it into throttle, brake and steer.">
</p>

- **SimLingo** decides what to do: change lane, turn or stop. In a lane change the NMPC follows its predicted path; in
  a turn, the map's junction lane that its path picks; otherwise, the centre of the lane. Its speeds are used in
  those manoeuvres and when it asks to stop; otherwise the speed limit is the target. The NMPC plans in the car's own
  frame, from what the car measures (speedometer, IMU, its steering), with no global position.
- **The middle layer** (`middle_layer/`) stands in for a perception stack. It reads CARLA's ground truth, but is meant
  to give only what a stack on Bench2Drive's sensors could estimate: visible actors in range, the current state of
  lights and signs, the map, and how far the car can see. It does not give other agents' intentions, scenario
  triggers, occluded actors or future light phases. A learned perception model can later replace it behind the same
  `Scene`.
- **The NMPC** (`nmpc/`, C++, CasADi + FATROP) tracks the reference within the constraints of each manoeuvre: lane,
  movers, follow, stop, crossing, overtake, merge, turn, grip. Its planner solves the candidate manoeuvres in
  parallel and picks one.

The agent is `expert/agents/simlingo_nmpc_agent.py`: SimLingo's `LingoAgent` with its `control_pid` replaced by the
NMPC. SimLingo runs at 2 Hz, the planner at 5 Hz with a 2 s horizon, and control at 20 Hz, all in simulated time.

## Results

Bench2Drive, 220 routes:

| | Perception | Driving score | Success rate |
|---|---|---:|---:|
| SimLingo (base) | camera | 85.07 | 67.27 % |
| **SimLingo + NMPC (this repository)** | camera + privileged | **90.7** | **81.6 %** |
| PDM-Lite | privileged | 93.1 | 88.6 % |

- **SimLingo**: as published, with its own PID, the mean of 3 seeds ([paper](https://arxiv.org/abs/2503.09594)). It was
  not re-run here over the full set.
- **SimLingo + NMPC**: 27 December 2026, one try per route: 177 of the 217 routes scored. Three more have no score
  because the harness crashed; counted as failures, they make it 80.5 % (177/220).
- **PDM-Lite**: a rule-based expert, one run, a route without a result counted as 0
  ([details](sweeps/2026-11-25/report.md)).

The three come from different setups, so the gaps between them are indicative only. The NMPC's constraints also use
CARLA's ground truth, filtered to what sensors could see, which SimLingo alone does not have: the gain over SimLingo
is not from control alone.

## Layout

| | |
|---|---|
| `nmpc/` | the NMPC: framework, cost, the manoeuvres' constraints, the planner; paths, `shared_param.hpp` ([its README](nmpc/README.md)) |
| `middle_layer/` | perception: sensors (actors, the map's lanes and stops, the depth camera's sight) and their post-processing ([its README](middle_layer/README.md)) |
| `sim/urban/` | closed-loop scenarios for the NMPC without CARLA (`build/urban_scenarios`) |
| `bindings/expertctl.cpp` | the Python module `expertctl` |
| `expert/` | frames, SimLingo's reference (`simlingo_ref.py`), MKZ actuation, the live view, and the agent (`agents/`) |
| `config/vehicles/` | the Lincoln MKZ's parameters and measured actuation tables |
| `scripts/` | CARLA, SimLingo and Bench2Drive: install, run, score, replay; MKZ identification |
| `sweeps/` | runs over many routes: reports, per-route results and the scripts that made them |
| `tests/` | the Python tests; no CARLA server needed |

## Setup

Linux with an NVIDIA GPU, CMake 3.18+ and Eigen 3.3+. The downloads take about 25 GB; `external/` may be a symlink,
to share them between checkouts.

```bash
scripts/install_carla.sh        # CARLA 0.9.15 into external/carla
scripts/install_simlingo.sh     # SimLingo, its checkpoint, Bench2Drive and the Python 3.10 environment
cmake -S . -B build && cmake --build build -j    # builds against external/simlingo_venv's Python
external/simlingo_venv/bin/python -m pytest -q
ctest --test-dir build --output-on-failure
```

The Python tests pass. `ctest` does not yet: 9 of the 52 offline scenarios fail their checks (`parked_car_wait@local`,
both `pedestrian_behind_van` and all six `tight_turn_*`).

## Bench2Drive

```bash
scripts/run_bench2drive.sh --routes 0-19 --no-cot --fast    # SimLingo with its PID, as published (the baseline)
scripts/run_bench2drive.sh --agent simlingo_nmpc --routes 0-19 --no-cot --fast    # SimLingo through the NMPC
```

## Documentation

| | |
|---|---|
| [docs/learnings.md](docs/learnings.md) | the engineering log: what each run taught, with its evidence |
| [docs/improvements_vs_pdm.md](docs/improvements_vs_pdm.md) | closing the gap to PDM-Lite |
| [docs/vehicle_parameters.md](docs/vehicle_parameters.md) | where the MKZ's numbers come from |
| Run reports | [lane keeping and traffic](docs/reports/2026-11-01-lane-keeping-and-traffic/README.md), [overtakes and turns](docs/reports/2026-11-12-overtakes-and-turns/README.md) |
| [docs/architecture.pdf](docs/architecture.pdf) | the architecture as of 29 October 2026, before the code moved to `nmpc/` and `middle_layer/` |

## Credits

This project stands on the work of others:

- **[SimLingo](https://github.com/RenzKa/simlingo)** (Renz et al., CVPR 2025) is the driving model. Its published
  checkpoint is used as is; the agent here subclasses its `LingoAgent`.
- **[Bench2Drive](https://github.com/Thinklab-SJTU/Bench2Drive)** (Jia et al., NeurIPS 2024) provides the routes, the
  scenarios and the scoring.
- **[PDM-Lite](https://github.com/OpenDriveLab/DriveLM/tree/DriveLM-CARLA/pdm_lite)** (from DriveLM, Sima et al.,
  ECCV 2024) is the reference expert. Much of the junction driving here follows its behaviour: how it launches, how it
  grows and forecasts other cars' boxes, and how it judges a gap. The code comments say where.
- **[CARLA](https://github.com/carla-simulator/carla)** (Dosovitskiy et al., CoRL 2017) is the simulator.
- **[CasADi](https://web.casadi.org)** (Andersson et al., 2019) and **[FATROP](https://github.com/meco-group/fatrop)**
  (Vanroye et al., IROS 2023) model and solve the NMPC.
- [Eigen](https://eigen.tuxfamily.org), [pybind11](https://github.com/pybind/pybind11) and
  [nlohmann/json](https://github.com/nlohmann/json) are used throughout the C++ code.

The path geometry, the vehicle model and the CARLA scripts began in the author's earlier
[carla-track-control](https://github.com/Jharsh01/carla-track-control).

<details>
<summary>BibTeX</summary>

```bibtex
@inproceedings{Renz2025cvpr,
  title={SimLingo: Vision-Only Closed-Loop Autonomous Driving with Language-Action Alignment},
  author={Renz, Katrin and Chen, Long and Arani, Elahe and Sinavski, Oleg},
  booktitle={Conference on Computer Vision and Pattern Recognition (CVPR)},
  year={2025}
}
@inproceedings{Jia2024NeurIPS,
  title={Bench2Drive: Towards Multi-Ability Benchmarking of Closed-Loop End-To-End Autonomous Driving},
  author={Xiaosong Jia and Zhenjie Yang and Qifeng Li and Zhiyuan Zhang and Junchi Yan},
  booktitle={NeurIPS 2024 Datasets and Benchmarks Track},
  year={2024}
}
@inproceedings{Sima2024ECCV,
  title={DriveLM: Driving with Graph Visual Question Answering},
  author={Chonghao Sima and Katrin Renz and Kashyap Chitta and Li Chen and Hanxue Zhang and Chengen Xie and Jens Beißwenger and Ping Luo and Andreas Geiger and Hongyang Li},
  booktitle={Proc. of the European Conf. on Computer Vision (ECCV)},
  year={2024}
}
@inproceedings{Dosovitskiy17,
  title={{CARLA}: {An} Open Urban Driving Simulator},
  author={Alexey Dosovitskiy and German Ros and Felipe Codevilla and Antonio Lopez and Vladlen Koltun},
  booktitle={Proceedings of the 1st Annual Conference on Robot Learning},
  pages={1--16},
  year={2017}
}
@article{Andersson2019,
  title={{CasADi}: a software framework for nonlinear optimization and optimal control},
  author={Joel A. E. Andersson and Joris Gillis and Greg Horn and James B. Rawlings and Moritz Diehl},
  journal={Mathematical Programming Computation},
  volume={11},
  number={1},
  pages={1--36},
  year={2019}
}
@inproceedings{vanroye2023fatrop,
  title={Fatrop: A fast constrained optimal control problem solver for robot trajectory optimization and control},
  author={Vanroye, Lander and Sathya, Ajay and De Schutter, Joris and Decr{\'e}, Wilm},
  booktitle={2023 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  pages={10036--10043},
  year={2023}
}
```

</details>

## Licence

The code written for this repository is under the [MIT licence](LICENSE). The projects above keep their own licences;
none of them is bundled here, the install scripts download them. Note that SimLingo is Apache-2.0 and Bench2Drive is
CC BY-NC-ND 4.0 (non-commercial, no derivatives). `scripts/simlingo.patch` changes files of SimLingo's repository and
contains excerpts of them, which stay under their original licence.
