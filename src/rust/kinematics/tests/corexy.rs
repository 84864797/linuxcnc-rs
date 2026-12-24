// SPDX-License-Identifier: GPL-2.0-only
use linuxcnc_kinematics::*;

type AxesTransform = extern "C" fn(&mut [f64; 9]);

const AXES: AxesTransform = rust_corexy_forward;
const AXES_INV: AxesTransform = rust_corexy_inverse;

fn nearest(actual: &[f64; 9], expected: &[f64; 9], tolerance: f64) {
    for (a, b) in actual.iter().zip(expected) {
        assert!((a - b).abs() <= tolerance, "{actual:?} != {expected:?}");
    }
}

#[test]
fn zero_position_is_identity() {
    let mut axes = [0.; 9];
    for transform in [AXES, AXES_INV] {
        transform(&mut axes);
        assert_eq!(axes, [0.; 9]);
    }
}

#[test]
fn signed_positions_keep_the_half_sum_and_half_difference() {
    let cases: [([f64; 9], [f64; 9]); 6] = [
        (
            [3., 1., 0., 0., 0., 0., 0., 0., 0.],
            [2., 1., 0., 0., 0., 0., 0., 0., 0.],
        ),
        (
            [-3., -1., 0., 0., 0., 0., 0., 0., 0.],
            [-2., -1., 0., 0., 0., 0., 0., 0., 0.],
        ),
        (
            [3., -1., 0., 0., 0., 0., 0., 0., 0.],
            [1., 2., 0., 0., 0., 0., 0., 0., 0.],
        ),
        (
            [1.5, -2.5, 0., 0., 0., 0., 0., 0., 0.],
            [-0.5, 2., 0., 0., 0., 0., 0., 0., 0.],
        ),
        (
            [0., 5., 0., 0., 0., 0., 0., 0., 0.],
            [2.5, -2.5, 0., 0., 0., 0., 0., 0., 0.],
        ),
        (
            [5., 0., 0., 0., 0., 0., 0., 0., 0.],
            [2.5, 2.5, 0., 0., 0., 0., 0., 0., 0.],
        ),
    ];
    for (joints, expected) in cases {
        let mut axes = joints;
        AXES(&mut axes);
        assert_eq!(axes, expected);
    }
}

#[test]
fn equal_and_opposite_joints_match_the_formula() {
    let mut axes = [7., 7., 0., 0., 0., 0., 0., 0., 0.];
    AXES(&mut axes);
    assert_eq!(&axes[..2], &[7., 0.]);
    let mut axes = [7., -7., 0., 0., 0., 0., 0., 0., 0.];
    AXES(&mut axes);
    assert_eq!(&axes[..2], &[0., 7.]);
    let mut axes = [-7., -7., 0., 0., 0., 0., 0., 0., 0.];
    AXES(&mut axes);
    assert_eq!(&axes[..2], &[-7., 0.]);
}

#[test]
fn single_joint_movement_splits_between_x_and_y() {
    let mut axes = [10., 0., 0., 0., 0., 0., 0., 0., 0.];
    AXES(&mut axes);
    assert_eq!(&axes[..2], &[5., 5.]);
    let mut axes = [0., 10., 0., 0., 0., 0., 0., 0., 0.];
    AXES(&mut axes);
    assert_eq!(&axes[..2], &[5., -5.]);
}

#[test]
fn large_and_non_integer_coordinates() {
    let mut axes = [1e6, -3e6, 0., 0., 0., 0., 0., 0., 0.];
    AXES(&mut axes);
    assert_eq!(&axes[..2], &[-1e6, 2e6]);
    let mut axes = [0.1, 0.2, 0., 0., 0., 0., 0., 0., 0.];
    AXES(&mut axes);
    nearest(
        &[
            0.5 * (0.1 + 0.2),
            0.5 * (0.1 - 0.2),
            0.,
            0.,
            0.,
            0.,
            0.,
            0.,
            0.,
        ],
        &axes,
        0.,
    );
}

#[test]
fn nine_axes_pass_through_unchanged() {
    let joints = [1., 2., 3., 4., 5., 6., 7., 8., 9.];
    let mut axes = joints;
    AXES(&mut axes);
    assert_eq!(&axes[2..], &joints[2..]);
    let mut axes = joints;
    AXES_INV(&mut axes);
    assert_eq!(&axes[2..], &joints[2..]);
}

#[test]
fn round_trip_recovers_the_original_pose() {
    let cases = [
        [0., 0., 0., 0., 0., 0., 0., 0., 0.],
        [12., -5., 3., 4., 5., 6., 7., 8., 9.],
        [1e-9, -2e-9, 1., -1., 2., -2., 3., -3., 4.],
        [1234.5678, -8765.4321, 0.5, 1., 2., 3., 4., 5., 6.],
    ];
    for joints in cases {
        let mut axes = joints;
        AXES(&mut axes);
        AXES_INV(&mut axes);
        nearest(&axes, &joints, 1e-9);
    }
}

#[test]
fn special_float_inputs_match_the_c_formula() {
    // The C plugin performs plain arithmetic without range checks.
    let mut axes = [f64::INFINITY, 1., 0., 0., 0., 0., 0., 0., 0.];
    AXES(&mut axes);
    assert!(axes[0].is_infinite() && axes[1].is_infinite());
    let mut axes = [1e308, 1e308, 0., 0., 0., 0., 0., 0., 0.];
    AXES(&mut axes);
    assert!(axes[0].is_infinite());
    let mut axes = [1., 1., f64::NAN, 0., 0., 0., 0., 0., 0.];
    AXES(&mut axes);
    assert_eq!(&axes[..2], &[1., 0.]);
    assert!(axes[2].is_nan());
}
