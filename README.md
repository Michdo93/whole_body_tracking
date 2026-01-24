# BeyondMimic Motion Tracking Code

[![IsaacSim](https://img.shields.io/badge/IsaacSim-4.5.0-silver.svg)](https://docs.omniverse.nvidia.com/isaacsim/latest/overview.html)
[![Isaac Lab](https://img.shields.io/badge/IsaacLab-2.1.0-silver)](https://isaac-sim.github.io/IsaacLab)
[![Python](https://img.shields.io/badge/python-3.10-blue.svg)](https://docs.python.org/3/whatsnew/3.10.html)
[![Linux platform](https://img.shields.io/badge/platform-linux--64-orange.svg)](https://releases.ubuntu.com/20.04/)
[![pre-commit](https://img.shields.io/badge/pre--commit-enabled-brightgreen?logo=pre-commit&logoColor=white)](https://pre-commit.com/)
[![License](https://img.shields.io/badge/license-MIT-yellow.svg)](https://opensource.org/license/mit)

[[Website]](https://beyondmimic.github.io/)
[[Arxiv]](https://arxiv.org/abs/2508.08241)
[[Video]](https://youtu.be/RS_MtKVIAzY)

## Overview

BeyondMimic is a versatile humanoid control framework that provides highly dynamic motion tracking with the
state-of-the-art motion quality on real-world deployment and steerable test-time control with guided diffusion-based
controllers.

This repo covers the motion tracking training in BeyondMimic. **You should be able to
train any sim-to-real-ready motion in the LAFAN1 dataset either for the 23DoF or 29DoF G1, without tuning any parameters**.

For sim-to-sim and sim-to-real deployment, please refer to
the [motion_tracking_controller](https://github.com/HybridRobotics/motion_tracking_controller).

### Alternative Implementations

- There is an alternative reproduction of BeyondMimic in [mjlab](https://github.com/mujocolab/mjlab), a new Isaac Lab-style manager API powered by MuJoCo-Warp for RL and robotics research. See the implementation [here](https://github.com/mujocolab/mjlab/blob/main/src/mjlab/tasks/tracking/tracking_env_cfg.py).

## Installation

- Install Isaac Lab v2.1.0 by following
  the [installation guide](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html). We recommend
  using the conda installation as it simplifies calling Python scripts from the terminal.

- Clone this repository separately from the Isaac Lab installation (i.e., outside the `IsaacLab` directory):

```bash
# Option 1: SSH
git clone git@github.com:HybridRobotics/whole_body_tracking.git

# Option 2: HTTPS
git clone https://github.com/HybridRobotics/whole_body_tracking.git
```

- Using a Python interpreter that has Isaac Lab installed, install the library

> **Note:** The robot description files (including custom G1 23dof support) are now included in the repository under `source/whole_body_tracking/whole_body_tracking/assets/unitree_description/`. No separate download is needed.

```bash
python -m pip install -e source/whole_body_tracking
```

## Motion Tracking

### Motion Preprocessing & Registry Setup

In order to manage the large set of motions we used in this work, we leverage the WandB registry to store and load
reference motions automatically.
Note: The reference motion should be retargeted and use generalized coordinates only.

- Gather the reference motion datasets (please follow the original licenses), we use the same convention as .csv of
  Unitree's dataset

    - Unitree-retargeted LAFAN1 Dataset is available
      on [HuggingFace](https://huggingface.co/datasets/lvhaidong/LAFAN1_Retargeting_Dataset)
    - Sidekicks are from [KungfuBot](https://kungfu-bot.github.io/)
    - Christiano Ronaldo celebration is from [ASAP](https://github.com/LeCAR-Lab/ASAP).
    - Balance motions are from [HuB](https://hub-robot.github.io/)


- Log in to your WandB account; access Registry under Core on the left. Create a new registry collection with the name "
  Motions" and artifact type "All Types".

- Activate `env_isaaclab` conda environment.

```bash

conda activate env_isaaclab
```

- Convert retargeted motions to include the maximum coordinates information (body pose, body velocity, and body
  acceleration) via forward kinematics,

```bash

python scripts/csv_to_npz.py --input_file /path/to/{motion_name}.csv --input_fps 30 --output_name {motion_name} --headless
```

This will automatically upload the processed motion file to the WandB registry with output name {motion_name}.

- Test if the WandB registry works properly by replaying the motion in Isaac Sim:

```bash
python scripts/replay_npz.py --registry_name={your-organization}-org/wandb-registry-motions/{motion_name}
```

- Debugging
    - Make sure to export WANDB_ENTITY to your organization name, not your personal username.
    - If /tmp folder is not accessible, modify csv_to_npz.py L319 & L326 to a temporary folder of your choice.

### Policy Training

- Train policy by the following command:

```bash
python scripts/rsl_rl/train.py --task=Tracking-Flat-G1-v0 \
--registry_name {your-organization}-org/wandb-registry-motions/{motion_name} \
--headless --logger wandb --log_project_name {project_name} --run_name {run_name}
```

### Policy Evaluation

- Play the trained policy by the following command:

```bash
python scripts/rsl_rl/play.py --task=Tracking-Flat-G1-v0 --num_envs=2 --wandb_path={wandb-run-path}
```

The WandB run path can be located in the run overview. It follows the format {your_organization}/{project_name}/ along
with a unique 8-character identifier. Note that run_name is different from run_path.

## Code Structure

Below is an overview of the code structure for this repository:

- **`source/whole_body_tracking/whole_body_tracking/tasks/tracking/mdp`**
  This directory contains the atomic functions to define the MDP for BeyondMimic. Below is a breakdown of the functions:

    - **`commands.py`**
      Command library to compute relevant variables from the reference motion, current robot state, and error
      computations. This includes pose and velocity error calculation, initial state randomization, and adaptive
      sampling.

    - **`rewards.py`**
      Implements the DeepMimic reward functions and smoothing terms.

    - **`events.py`**
      Implements domain randomization terms.

    - **`observations.py`**
      Implements observation terms for motion tracking and data collection.

    - **`terminations.py`**
      Implements early terminations and timeouts.

- **`source/whole_body_tracking/whole_body_tracking/tasks/tracking/tracking_env_cfg.py`**
  Contains the environment (MDP) hyperparameters configuration for the tracking task.

- **`source/whole_body_tracking/whole_body_tracking/tasks/tracking/config/g1/agents/rsl_rl_ppo_cfg.py`**
  Contains the PPO hyperparameters for the tracking task.

- **`source/whole_body_tracking/whole_body_tracking/robots`**
  Contains robot-specific settings, including armature parameters, joint stiffness/damping calculation, and action scale
  calculation.

- **`scripts`**
  Includes utility scripts for preprocessing motion data, training policies, and evaluating trained policies.

This structure is designed to ensure modularity and ease of navigation for developers expanding the project.

# G1 DoF Configuration Guide

This project now supports both 23 DoF and 29 DoF versions of the G1 robot. The configuration is flexible and can be switched via environment variables or command-line arguments.

## Overview

The G1 robot has two configurations:
- **23 DoF**: Simplified version without waist roll/pitch and wrist pitch/yaw joints
- **29 DoF**: Full version with all joints (default in original repo, now 23 is default)

## Configuration Methods

### Method 1: Environment Variable (Training & Evaluation)

Set the `G1_DOF` environment variable before running any scripts:

```bash
# For 23 DoF (default)
export G1_DOF=23
python scripts/rsl_rl/train.py --task=Humanoid-v0 ...

# For 29 DoF
export G1_DOF=29
python scripts/rsl_rl/train.py --task=Humanoid-v0 ...
```

### Method 2: Command-Line Argument (CSV to NPZ conversion)

For the motion conversion script, use the `--dof` argument:

```bash
# Convert motion for 23 DoF robot
python scripts/csv_to_npz.py \
    --input_file motions/dance1_subject2.csv \
    --input_fps 30 \
    --frame_range 122 722 \
    --output_name dance1_subject2 \
    --output_fps 50 \
    --dof 23

# Convert motion for 29 DoF robot
python scripts/csv_to_npz.py \
    --input_file motions/dance1_subject2.csv \
    --input_fps 30 \
    --frame_range 122 722 \
    --output_name dance1_subject2 \
    --output_fps 50 \
    --dof 29
```

## Differences Between DoF Versions

### Joint Configuration

**23 DoF** excludes these joints:
- `waist_roll_joint`
- `waist_pitch_joint`
- `left_wrist_pitch_joint`
- `left_wrist_yaw_joint`
- `right_wrist_pitch_joint`
- `right_wrist_yaw_joint`

**29 DoF** includes all joints listed above.

### Body Tracking

The body names used for tracking also differ:

**23 DoF** uses:
- `left_wrist_roll_rubber_hand`
- `right_wrist_roll_rubber_hand`

**29 DoF** uses:
- `left_wrist_yaw_link`
- `right_wrist_yaw_link`

### URDF Files

- **23 DoF**: `unitree_description/urdf/g1_23dof/g1_23dof.urdf`
- **29 DoF**: `unitree_description/urdf/g1/main.urdf`

## Implementation Details

The DoF configuration is managed through:

1. **robots/g1.py**: Contains factory functions that generate appropriate configurations based on DoF version
   - `_get_g1_urdf_path(dof)`: Returns correct URDF path
   - `_get_g1_actuators(dof)`: Returns actuator configuration
   - `get_g1_joint_names(dof)`: Returns list of joint names
   - `get_g1_body_names(dof)`: Returns list of body names for tracking

2. **csv_to_npz.py**: Uses `--dof` argument to set the appropriate joint list

3. **flat_env_cfg.py**: Automatically uses the DoF version specified via `G1_DOF` environment variable

## Migration from Previous Code

If you have existing code that was hardcoded for 23 DoF:

1. **For training/evaluation**: Set `export G1_DOF=23` (or `29` for the full version)
2. **For CSV conversion**: Add `--dof 23` (or `--dof 29`) to your command
3. **For code importing g1 configs**: The configuration will automatically use the DoF version from the environment

## Best Practices

1. Always be consistent with the DoF version across your workflow:
   - Use the same DoF for motion conversion, training, and evaluation
   
2. When sharing trained models, document which DoF version was used

3. Motion files created for 23 DoF won't work with 29 DoF robots and vice versa (different joint counts)

4. Default is 23 DoF if not specified (to maintain compatibility with current branch)

