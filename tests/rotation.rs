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

//! The scipy `Rotation` subset against golden values from scipy 1.18.0 /
//! numpy 2.5.2 (see `dev/golden.py`).  All comparisons are in `f64` with
//! an absolute tolerance of 1e-9, far tighter than the `f32` narrowing the
//! published poses go through, and loose enough to absorb libm-vs-numpy
//! last-ulp trigonometry differences.

use dora_openarm_keyboard_rust::rotation::Rotation;

const TOLERANCE: f64 = 1e-9;

fn assert_close(actual: &[f64], expected: &[f64], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what} length");
    for (index, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert!((a - e).abs() <= TOLERANCE, "{what}[{index}]: {a} != {e}");
    }
}

#[test]
fn from_euler_home_matches_scipy() {
    let quat = Rotation::from_euler_xyz_degrees(0.0, -90.0, 0.0).as_quat_xyzw();
    let expected = [0.0, -0.7071067811865475, 0.0, 0.7071067811865476];
    assert_close(&quat, &expected, "home quat");
}

#[test]
fn from_euler_mixed_angles_matches_scipy() {
    let quat = Rotation::from_euler_xyz_degrees(10.0, 20.0, 30.0).as_quat_xyzw();
    let expected = [
        0.03813457647485015,
        0.18930785741199999,
        0.2392983377447303,
        0.9515485246437885,
    ];
    assert_close(&quat, &expected, "10/20/30 quat");
}

#[test]
fn from_rotvec_matches_scipy() {
    let quat = Rotation::from_rotvec([0.01, -0.02, 0.03]).as_quat_xyzw();
    let expected = [
        0.004999708338437457,
        -0.009999416676874914,
        0.014999125015312371,
        0.9998250051041071,
    ];
    assert_close(&quat, &expected, "rotvec quat");
}

#[test]
fn from_rotvec_small_angle_taylor_branch_matches_scipy() {
    let quat = Rotation::from_rotvec([1e-5, -2e-5, 3e-5]).as_quat_xyzw();
    let expected = [
        4.999999999708334e-6,
        -9.999999999416668e-6,
        1.4999999999125e-5,
        0.999999999825,
    ];
    assert_close(&quat, &expected, "small rotvec quat");
}

#[test]
fn zero_rotvec_is_identity() {
    let quat = Rotation::from_rotvec([0.0, 0.0, 0.0]).as_quat_xyzw();
    assert_close(&quat, &[0.0, 0.0, 0.0, 1.0], "zero rotvec");
}

#[test]
fn composition_applies_the_right_operand_first_like_scipy() {
    let composed = Rotation::from_euler_xyz_degrees(10.0, 20.0, 30.0)
        .compose(Rotation::from_rotvec([0.05, -0.1, 0.2]));
    let expected = [
        0.0924494639794748,
        0.14275772313394186,
        0.32605158600857076,
        0.929926713433277,
    ];
    assert_close(&composed.as_quat_xyzw(), &expected, "composed quat");
}

#[test]
fn as_euler_roundtrips_like_scipy() {
    let composed = Rotation::from_euler_xyz_degrees(10.0, 20.0, 30.0)
        .compose(Rotation::from_rotvec([0.05, -0.1, 0.2]));
    let expected = [15.71182015058168, 11.842486351039089, 40.283171856122685];
    assert_close(&composed.as_euler_xyz_degrees(), &expected, "euler");
}

// scipy's gimbal-lock convention: "Setting third angle to zero since it is
// not possible to uniquely determine all angles."  Golden values from
// Rotation.from_euler("xyz", (25, +/-90, 10)).as_euler("xyz", degrees=True).
#[test]
fn as_euler_gimbal_lock_negative_pitch_folds_yaw_into_roll() {
    let locked = Rotation::from_euler_xyz_degrees(25.0, -90.0, 10.0);
    let expected_quat = [
        0.21263110997159387,
        -0.6743797232066278,
        0.21263110997159387,
        0.6743797232066279,
    ];
    assert_close(&locked.as_quat_xyzw(), &expected_quat, "locked quat");
    let expected = [35.00000000000001, -89.99999999999999, 0.0];
    // The pitch is representation-limited, so allow the printed-value
    // tolerance rather than exact equality with scipy's -89.99999999999999.
    let angles = locked.as_euler_xyz_degrees();
    assert!(
        (angles[0] - expected[0]).abs() <= 1e-6,
        "roll {}",
        angles[0]
    );
    assert!(
        (angles[1] - expected[1]).abs() <= 1e-6,
        "pitch {}",
        angles[1]
    );
    assert!(angles[2].abs() <= 1e-12, "yaw {}", angles[2]);
}

#[test]
fn as_euler_gimbal_lock_positive_pitch_folds_yaw_into_roll() {
    let locked = Rotation::from_euler_xyz_degrees(25.0, 90.0, 10.0);
    let expected_quat = [
        0.09229595564125728,
        0.7010573846499779,
        -0.09229595564125724,
        0.701057384649978,
    ];
    assert_close(&locked.as_quat_xyzw(), &expected_quat, "locked quat");
    let angles = locked.as_euler_xyz_degrees();
    assert!(
        (angles[0] - 14.999999999999998).abs() <= 1e-6,
        "roll {}",
        angles[0]
    );
    assert!((angles[1] - 90.0).abs() <= 1e-6, "pitch {}", angles[1]);
    assert!(angles[2].abs() <= 1e-12, "yaw {}", angles[2]);
}

#[test]
fn as_euler_at_home_reports_positive_zeros() {
    let angles = Rotation::from_euler_xyz_degrees(0.0, -90.0, 0.0).as_euler_xyz_degrees();
    assert!(angles[0].abs() <= 1e-12);
    assert!((angles[1] + 90.0).abs() <= 1e-6);
    assert!(angles[2].abs() <= 1e-12);
    // Upstream's describe() prints "+0", so the zeros must not be -0.0.
    assert!(angles[0].is_sign_positive(), "roll is +0.0");
    assert!(angles[2].is_sign_positive(), "yaw is +0.0");
}

#[test]
fn identity_is_the_null_rotation() {
    assert_close(
        &Rotation::identity().as_quat_xyzw(),
        &[0.0, 0.0, 0.0, 1.0],
        "identity",
    );
    assert_close(
        &Rotation::identity().as_euler_xyz_degrees(),
        &[0.0, 0.0, 0.0],
        "identity euler",
    );
}
