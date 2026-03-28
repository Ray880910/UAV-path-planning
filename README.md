# UAV Routing

This project studies UAV routing for smart-farm MCU charging and route planning.

## What Is Included

- `uav_routing/config.py`: shared energy parameters, thresholds, and default MCU maps
- `uav_routing/energy.py`: flight and charging energy calculations
- `uav_routing/models.py`: core data models
- `uav_routing/sim/simulator.py`: shared route simulator
- `uav_routing/routing/ourmethod.py`: main ECRACA planner
- `uav_routing/routing/baseline_*.py`: Greedy ECRACA planner
- `uav_routing/run_ourmethod.py`: run the ECRACA planner across maps and rounds
- `uav_routing/run_compare.py`: quick single-run planner comparison
- `uav_routing/run_compare_rounds.py`: multi-round planner comparison with charts
- `uav_routing/compare_ortools_ourmethod.py`: OR-Tools versus ECRACA comparison
- `energy_paths.py`: small relay-energy analysis script

## Install

Create or activate a virtual environment, then install dependencies:

```bash
pip install -r requirements.txt
```

## Recommended Environments In This Workspace

- `.venv`: general development environment
- `.venv_ortools`: OR-Tools-focused environment
- `sb3-env`: reinforcement-learning environment

If you only want to run the current routing and comparison scripts, `.venv` or `.venv_ortools` is enough.

## Common Commands

Run the ECRACA planner:

```bash
python -m uav_routing.run_ourmethod
```

Quick comparison on the default map:

```bash
python -m uav_routing.run_compare
```

Multi-round comparison:

```bash
python -m uav_routing.run_compare_rounds
```

OR-Tools comparison:

```bash
python -m uav_routing.compare_ortools_ourmethod
```

Small relay-energy analysis:

```bash
python energy_paths.py
```

## Notes

- The repository currently contains many generated image outputs from earlier experiments.
- `requirements.txt` is now aimed at the practical experiment setup in this workspace, including OR-Tools and SB3-related packages.
- The PPO planner file is still a placeholder and is not part of the active workflow.
