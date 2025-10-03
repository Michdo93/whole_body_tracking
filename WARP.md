# WARP.md

This file provides guidance to WARP (warp.dev) when working with code in this repository.

## Overview

This repository implements the **BeyondMimic motion tracking training system** - a versatile humanoid control framework for training sim-to-real-ready motion tracking policies. It is built on Isaac Lab 2.1.0 and Isaac Sim 4.5.0.

The system trains policies to track reference motions (e.g., from LAFAN1, KungfuBot, ASAP, HuB datasets) using PPO reinforcement learning with DeepMimic-style rewards.

## Prerequisites

- Isaac Lab v2.1.0 must be installed (typically via conda)
- Python 3.10
- WandB account configured for registry access (motion storage)
- This is an extension package installed separately from Isaac Lab

## Installation

```bash
# Install the extension (from repo root)
python -m pip install -e source/whole_body_tracking

# Download robot assets (G1 robot description)
curl -L -o unitree_description.tar.gz https://storage.googleapis.com/qiayuanl_robot_descriptions/unitree_description.tar.gz && \
tar -xzf unitree_description.tar.gz -C source/whole_body_tracking/whole_body_tracking/assets/ && \
rm unitree_description.tar.gz
```

## Development Commands

### Code Quality

```bash
# Format code with black (120 char line length)
black --line-length 120 --preview source/whole_body_tracking/

# Run isort (black profile)
isort --profile black source/whole_body_tracking/

# Run flake8 linting
flake8 source/whole_body_tracking/

# Run all pre-commit hooks
pre-commit run --all-files
```

### Motion Processing

```bash
# Convert CSV motion to NPZ with max coordinates (uploads to WandB registry)
python scripts/csv_to_npz.py \
  --input_file {motion_name}.csv \
  --input_fps 30 \
  --output_name {motion_name} \
  --headless

# Test motion playback from registry
python scripts/replay_npz.py \
  --registry_name={your-organization}-org/wandb-registry-motions/{motion_name}
```

### Training

```bash
# Train tracking policy
python scripts/rsl_rl/train.py \
  --task=Tracking-Flat-G1-v0 \
  --registry_name {your-organization}-org/wandb-registry-motions/{motion_name} \
  --headless \
  --logger wandb \
  --log_project_name {project_name} \
  --run_name {run_name}

# Available task variants:
# - Tracking-Flat-G1-v0 (standard)
# - Tracking-Flat-G1-Wo-State-Estimation-v0 (without state estimation)
# - Tracking-Flat-G1-Low-Freq-v0 (lower control frequency)
```

### Evaluation

```bash
# Play trained policy (downloads from WandB)
python scripts/rsl_rl/play.py \
  --task=Tracking-Flat-G1-v0 \
  --num_envs=2 \
  --wandb_path={your_organization}/{project_name}/{run_id}

# Note: run_path format is {org}/{project}/{run_id}, NOT run_name
# Automatically downloads motion file from artifacts
# Exports policy to ONNX in logs/rsl_rl/{experiment}/exported/
```

## Architecture

### High-Level Structure

The codebase follows Isaac Lab's manager-based RL environment pattern:

1. **MDP Definition** (`tasks/tracking/mdp/`): Atomic functions defining the Markov Decision Process
2. **Environment Configuration** (`tasks/tracking/tracking_env_cfg.py`): MDP hyperparameters
3. **Robot Configuration** (`robots/`): Robot-specific actuator settings, action scaling
4. **Task Registration** (`tasks/tracking/config/g1/__init__.py`): Gymnasium environment registration

### Key Components

#### MotionCommand System

The `MotionCommand` class (`mdp/commands.py`) is central to the tracking framework:

- Loads preprocessed motion from NPZ files (joint positions, body poses, velocities)
- Manages motion timesteps for each parallel environment
- Computes tracking errors (anchor position, orientation, body poses, joint positions)
- Implements **adaptive sampling** using failure-weighted bins for curriculum learning
- Provides both absolute world-frame and relative anchor-frame coordinates

#### MDP Functions (`tasks/tracking/mdp/`)

- **`commands.py`**: Motion loading, error computation, adaptive sampling, coordinate transformations
- **`rewards.py`**: DeepMimic exponential rewards for pose/velocity tracking
- **`observations.py`**: Policy observations (relative body poses, velocities, actions) and privileged critic observations
- **`terminations.py`**: Early termination conditions (bad anchor pose, end-effector tracking failure)
- **`events.py`**: Domain randomization (physics materials, COM perturbations, pushes)

#### Robot Configuration (`robots/g1.py`)

- Defines actuator groups (legs, feet, waist, arms) with motor-specific parameters
- Calculates stiffness/damping from armature and natural frequency (10 Hz, 2.0 damping ratio)
- Computes action scales: `0.25 * effort_limit / stiffness` for normalized actions
- Sets joint position limits and initial pose

#### Environment Variants

Three registered environments for G1:
1. **Tracking-Flat-G1-v0**: Standard configuration
2. **Tracking-Flat-G1-Wo-State-Estimation-v0**: Removes anchor position and base velocity observations (blind tracking)
3. **Tracking-Flat-G1-Low-Freq-v0**: Reduced control frequency (decimation/LOW_FREQ_SCALE)

### Motion Data Format

NPZ files contain (preprocessed via `csv_to_npz.py`):
- `fps`: Motion framerate
- `joint_pos`, `joint_vel`: Generalized coordinates
- `body_pos_w`, `body_quat_w`, `body_lin_vel_w`, `body_ang_vel_w`: Maximum coordinates (computed via FK)

CSV format follows Unitree's retargeting convention.

## Important Patterns

### WandB Registry Integration

- Motion files are stored in WandB registry (`{org}-org/wandb-registry-motions/{name}`)
- Training automatically downloads motion from registry
- Set `WANDB_ENTITY` environment variable to organization name (not username)
- Registry artifacts are linked to training runs for reproducibility

### Coordinate Frames

The system uses multiple coordinate frames:
- **World frame (`_w`)**: Absolute simulation coordinates
- **Anchor-relative frame**: Body poses relative to torso anchor (for observations)
- **Body frame (`_b`)**: Local body coordinates

Observations use anchor-relative coordinates to improve learning, but rewards compute errors in world frame.

### Adaptive Curriculum

The `MotionCommand` tracks per-timestep failure rates across the motion, creating a failure-weighted sampling distribution. This focuses training on difficult motion phases.

### Actuator Modeling

G1 uses different motor types with specific armatures:
- ARMATURE_7520_14/22: Hip/knee joints (larger motors)
- ARMATURE_5020: Feet, waist, arm joints (medium motors)
- ARMATURE_4010: Wrist joints (small motors)

Stiffness = armature * (2π * natural_freq)²
Damping = 2 * damping_ratio * armature * (2π * natural_freq)

## Configuration Notes

- **Decimation**: 4 (control at 50 Hz, sim at 200 Hz)
- **Episode length**: 10 seconds
- **Simulation timestep**: 0.005s
- **Default num_envs**: 4096
- **Action space**: Joint position targets (with default offset)
- **Observation history**: Includes last action

## Code Style

- Black formatter: 120 character line length, `--preview` flag
- isort: Black profile, custom sections for Isaac Lab packages
- flake8: Max complexity 30, ignores E402, E501, W503, E203
- Type hints: Python 3.10+, pyright with basic type checking

## Debugging Tips

- Use `--video` flag to record training/evaluation episodes
- Check WandB logs for tracking errors per motion timestep
- Verify motion registry with `replay_npz.py` before training
- If `/tmp` folder issues, modify `csv_to_npz.py` lines 319 & 326
- ONNX export is automatic during play.py (saved to `exported/` directory)
