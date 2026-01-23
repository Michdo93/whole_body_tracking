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
