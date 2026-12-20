# CLAUDE.md

## What this is

`auto_robot_design` (package dir `auto_robot_design/`, distribution name `auto-robotics-design`) is the code of
"Computational Design of Closed Linkages For Robotic Limbs" (IROS 2025, ITMO BE2R lab). It describes planar leg
mechanisms as graphs of joint points, builds Pinocchio models with closed-loop constraints from them, computes
kinetostatic criteria along foot trajectories (closed-loop IK, Jacobians, actuated mass, impact mitigation factor),
and optimises the link geometry of each topology with pymoo multi-objective algorithms (AGE-MOEA-II).

## Layout

- `auto_robot_design/description/` – joint points and graphs (`kinematics.py`), graph → URDF/Pinocchio builders
  (`builder.py`: `ParametrizedBuilder`, `jps_graph2pinocchio_robot[_3d_constraints]`), mesh builders.
- `auto_robot_design/generator/topologies/` – `GraphManager2L` and nine hand-made presets with bounds
  (`bounds_preset.py: get_preset_by_index_with_bounds(idx)`, idx -1…8).
- `auto_robot_design/generator/branch_generator/` – newer rule-based generator (`Generator2DRotational`,
  `MutableGraphManager`) used by `apps/opt.py` and `apps/optimization.ipynb`.
- `auto_robot_design/kinematics/` – closed-loop IK/Jacobians, criteria (`calc_criterion.py`), `CriteriaAggregator`.
- `auto_robot_design/optimization/` – rewards (`rewards/`), pymoo problems (`problems.py: MultiCriteriaProblem`),
  `PymooOptimizer`, `ProblemSaver` (writes `./results/<name>/`).
- `auto_robot_design/utils/configs.py` – ready-made configurations, e.g. `inertial_config_two_link_six_trajectories()`
  returning builder, criteria aggregator, reachability constraint and reward manager (3 step + 3 vertical trajectories).
- `apps/` – `optimization.ipynb` (README example), `first_optimization_setup.ipynb` (presets 0, 2, 6, 8;
  64 population × 50 generations × 8 processes), `opt.py` (script version, 2 × 2 smoke run).

## Build / run (native)

```
conda env create -f environment.yml   # env name in the file is j_moves_new
pip install -e .
```

## Docker (replication)

The upstream `Dockerfile` cannot be built (it copies `environment_jmoves.yml` and `meshcat-0.3.2.tar.gz`, which are
not in the repository). `docker/Dockerfile.demo` (miniforge3, Python 3.10, pinocchio 3.7.0, pinned mid-2025 pip
packages) is used instead:

```
docker build -f docker/Dockerfile.demo -t osrr/licaibeerlab__auto-robotics-design:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/licaibeerlab__auto-robotics-design:demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/licaibeerlab__auto-robotics-design:demo bash docker/run_notebook.sh
```

- `docker/run_demo.py` – reduced AGE-MOEA-II optimisation of presets 0, 2 and the two `apps/opt.py` generator
  topologies; prints `[demo] RESULT: PASS|FAIL`. Works around two upstream API mismatches (see its docstring):
  `GraphManager2L` lacks `current_mutation_ranges`/`get_central_graph`; `MutableGraphManager` adds the mutation
  origin twice (`DEMO_RANGE_FIX=0` shows the unpatched behaviour).
- `docker/run_notebook.sh` + `docker/reduce_notebook.py` – execute a reduced copy of an `apps/` notebook with papermill.
- CPU only; no GPU code in the repository.
