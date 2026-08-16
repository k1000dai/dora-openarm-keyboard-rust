// Copyright 2026 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Pose integration for keyboard teleoperation, ported from upstream
//! `teleop.py`.
//!
//! This module holds the whole teleoperation state machine and knows
//! nothing about dora or the keyboard listener, so it can be exercised
//! without a dataflow or a keyboard.  The binary supplies the events and
//! publishes the results.
//!
//! Held keys are read as velocities: each `step` advances the target pose
//! by `speed * scale * dt` along every axis whose key is down.
//! Orientation is integrated in the **tool frame** (`r_new = r_cur *
//! delta`), which keeps roll, pitch and yaw meaningful relative to the
//! gripper rather than the world.

use std::collections::HashSet;

use crate::keymap::{Kind, Side, binding};
use crate::rotation::Rotation;

/// End-effector home position of the right arm in the `arm_origin` frame.
pub const DEFAULT_HOME_RIGHT: [f64; 3] = [0.216, -0.1535, -0.22];
/// End-effector home position of the left arm in the `arm_origin` frame.
pub const DEFAULT_HOME_LEFT: [f64; 3] = [0.216, 0.1535, -0.22];
/// Home orientation as extrinsic x-y-z Euler angles in degrees.
pub const DEFAULT_HOME_RPY: [f64; 3] = [0.0, -90.0, 0.0];

/// Default translation speed in m/s.
pub const DEFAULT_LINEAR_SPEED: f64 = 0.05;
/// Default rotation speed in rad/s.
pub const DEFAULT_ANGULAR_SPEED: f64 = 0.5;
/// Default gripper speed in fraction/s.
pub const DEFAULT_GRIP_SPEED: f64 = 2.0;

/// Default lower workspace bound per axis.
pub const DEFAULT_POS_MIN: [f64; 3] = [-0.8, -0.8, -0.8];
/// Default upper workspace bound per axis.
pub const DEFAULT_POS_MAX: [f64; 3] = [0.8, 0.8, 0.8];

/// Lower clamp of the speed scale.
pub const MIN_SPEED_SCALE: f64 = 0.1;
/// Upper clamp of the speed scale.
pub const MAX_SPEED_SCALE: f64 = 10.0;

/// Fully open gripper angle, mirrored between the arms.  Kept identical to
/// dora-openarm-vr so a dataflow can swap one teleoperation source for the
/// other.
const GRIPPER_OPEN_ANGLE: f64 = 1.57 / 2.0;

/// Maps a grip fraction (0 open, 1 closed) to a gripper joint angle.
#[must_use]
pub fn map_grip_to_angle(grip: f64, side: Side) -> f64 {
    let magnitude = GRIPPER_OPEN_ANGLE * (1.0 - grip);
    match side {
        Side::Left => magnitude,
        Side::Right => -magnitude,
    }
}

/// Tracks which motion keys are down.
#[derive(Debug, Default)]
pub struct KeyState {
    held: HashSet<String>,
}

impl KeyState {
    /// Starts with nothing held.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Keys currently down.
    #[must_use]
    pub fn held(&self) -> &HashSet<String> {
        &self.held
    }

    /// Marks a key down.
    pub fn press(&mut self, key: &str) {
        self.held.insert(key.to_owned());
    }

    /// Marks a key up.
    pub fn release(&mut self, key: &str) {
        self.held.remove(key);
    }
}

/// Target pose of a single arm.
#[derive(Debug, Clone)]
pub struct ArmState {
    home_pos: [f64; 3],
    home_rot: Rotation,
    /// Target position in the `arm_origin` frame, metres.
    pub pos: [f64; 3],
    /// Target orientation.
    pub rot: Rotation,
    /// Grip close fraction: 0 fully open, 1 fully closed.
    pub grip: f64,
}

impl ArmState {
    /// Starts the arm at its home pose with the gripper fully open.
    #[must_use]
    pub fn new(home_pos: [f64; 3], home_rot: Rotation) -> Self {
        Self {
            home_pos,
            home_rot,
            pos: home_pos,
            rot: home_rot,
            grip: 0.0,
        }
    }

    /// Returns this arm to its home pose and opens the gripper.
    pub fn reset(&mut self) {
        self.pos = self.home_pos;
        self.rot = self.home_rot;
        self.grip = 0.0;
    }
}

/// Constructor parameters for [`TeleopState`], with upstream's defaults.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TeleopConfig {
    /// Right arm home position.
    pub home_right: [f64; 3],
    /// Left arm home position.
    pub home_left: [f64; 3],
    /// Home orientation, shared by both arms.
    pub home_rotation: Rotation,
    /// Translation speed in m/s.
    pub linear_speed: f64,
    /// Rotation speed in rad/s.
    pub angular_speed: f64,
    /// Gripper speed in fraction/s.
    pub grip_speed: f64,
    /// Lower workspace bound per axis.
    pub pos_min: [f64; 3],
    /// Upper workspace bound per axis.
    pub pos_max: [f64; 3],
}

impl Default for TeleopConfig {
    fn default() -> Self {
        Self {
            home_right: DEFAULT_HOME_RIGHT,
            home_left: DEFAULT_HOME_LEFT,
            home_rotation: Rotation::from_euler_xyz_degrees(
                DEFAULT_HOME_RPY[0],
                DEFAULT_HOME_RPY[1],
                DEFAULT_HOME_RPY[2],
            ),
            linear_speed: DEFAULT_LINEAR_SPEED,
            angular_speed: DEFAULT_ANGULAR_SPEED,
            grip_speed: DEFAULT_GRIP_SPEED,
            pos_min: DEFAULT_POS_MIN,
            pos_max: DEFAULT_POS_MAX,
        }
    }
}

/// Integrates held keys into a pair of end-effector pose targets.
#[derive(Debug)]
pub struct TeleopState {
    linear_speed: f64,
    angular_speed: f64,
    grip_speed: f64,
    pos_min: [f64; 3],
    pos_max: [f64; 3],
    right: ArmState,
    left: ArmState,
    /// Current speed multiplier, starts at 1 and clamps to
    /// [`MIN_SPEED_SCALE`]..[`MAX_SPEED_SCALE`].
    pub speed_scale: f64,
}

impl Default for TeleopState {
    fn default() -> Self {
        Self::new(TeleopConfig::default())
    }
}

impl TeleopState {
    /// Builds both arms at their home poses.
    #[must_use]
    pub fn new(config: TeleopConfig) -> Self {
        Self {
            linear_speed: config.linear_speed,
            angular_speed: config.angular_speed,
            grip_speed: config.grip_speed,
            pos_min: config.pos_min,
            pos_max: config.pos_max,
            right: ArmState::new(config.home_right, config.home_rotation),
            left: ArmState::new(config.home_left, config.home_rotation),
            speed_scale: 1.0,
        }
    }

    /// The target state of one arm.
    #[must_use]
    pub fn arm(&self, side: Side) -> &ArmState {
        match side {
            Side::Right => &self.right,
            Side::Left => &self.left,
        }
    }

    /// Multiplies the speed scale, clamped, and returns the new value.
    pub fn scale_speed(&mut self, factor: f64) -> f64 {
        self.speed_scale = (self.speed_scale * factor).clamp(MIN_SPEED_SCALE, MAX_SPEED_SCALE);
        self.speed_scale
    }

    /// Returns both arms to their home poses.
    pub fn reset(&mut self) {
        self.right.reset();
        self.left.reset();
    }

    /// Advances both targets by one timestep of the currently held keys.
    pub fn step(&mut self, dt: f64, held_keys: &HashSet<String>) {
        if dt <= 0.0 {
            return;
        }

        // Per-side accumulated key directions, upstream's `linear`,
        // `angular` and `grip` dicts.
        let mut linear = [[0.0_f64; 3]; 2];
        let mut angular = [[0.0_f64; 3]; 2];
        let mut grip = [0.0_f64; 2];

        for key in held_keys {
            let Some(binding) = binding(key) else {
                continue;
            };
            let side = side_index(binding.side);
            match binding.kind {
                Kind::Linear => linear[side][binding.axis] += binding.sign,
                Kind::Angular => angular[side][binding.axis] += binding.sign,
                Kind::Grip => grip[side] += binding.sign,
            }
        }

        let linear_step = self.linear_speed * self.speed_scale * dt;
        let angular_step = self.angular_speed * self.speed_scale * dt;
        let grip_step = self.grip_speed * self.speed_scale * dt;
        let (pos_min, pos_max) = (self.pos_min, self.pos_max);

        for side in [Side::Right, Side::Left] {
            let index = side_index(side);
            let arm = match side {
                Side::Right => &mut self.right,
                Side::Left => &mut self.left,
            };

            // Like upstream's unconditional `np.clip`, the position is
            // clamped even on a tick with no linear keys down.
            for axis in 0..3 {
                arm.pos[axis] = (arm.pos[axis] + linear[index][axis] * linear_step)
                    .clamp(pos_min[axis], pos_max[axis]);
            }

            let rotvec = [
                angular[index][0] * angular_step,
                angular[index][1] * angular_step,
                angular[index][2] * angular_step,
            ];
            if rotvec.iter().any(|component| *component != 0.0) {
                arm.rot = arm.rot.compose(Rotation::from_rotvec(rotvec));
            }

            // Zero means "no grip key or both grip keys": either way the
            // fraction is left untouched, like upstream's `if grip[side]:`.
            if grip[index] != 0.0 {
                arm.grip = (arm.grip + grip[index] * grip_step).clamp(0.0, 1.0);
            }
        }
    }

    /// Returns `[px, py, pz, qw, qx, qy, qz, gripper_angle]` as `f32`,
    /// narrowing only here like upstream's `dtype=np.float32` array.
    #[must_use]
    #[allow(clippy::cast_possible_truncation)]
    pub fn pose(&self, side: Side) -> [f32; 8] {
        let arm = self.arm(side);
        let [qx, qy, qz, qw] = arm.rot.as_quat_xyzw();
        [
            arm.pos[0] as f32,
            arm.pos[1] as f32,
            arm.pos[2] as f32,
            qw as f32,
            qx as f32,
            qy as f32,
            qz as f32,
            map_grip_to_angle(arm.grip, side) as f32,
        ]
    }

    /// One-line summary of the current state, for status logging.
    #[must_use]
    pub fn describe(&self) -> String {
        let mut parts = vec![format!("scale={:.2}", self.speed_scale)];
        for side in [Side::Right, Side::Left] {
            let arm = self.arm(side);
            let [roll, pitch, yaw] = arm.rot.as_euler_xyz_degrees();
            parts.push(format!(
                "{}: p=({:+.3},{:+.3},{:+.3}) rpy=({roll:+.0},{pitch:+.0},{yaw:+.0}) grip={:.2}",
                side.as_str(),
                arm.pos[0],
                arm.pos[1],
                arm.pos[2],
                arm.grip,
            ));
        }
        parts.join(" | ")
    }
}

const fn side_index(side: Side) -> usize {
    match side {
        Side::Right => 0,
        Side::Left => 1,
    }
}
