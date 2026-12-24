// SPDX-License-Identifier: GPL-2.0-only
use linuxcnc_kinematics::*;

type AxesTransform = extern "C" fn(&mut [f64; 9]);

#[test]
fn zero_degrees_leaves_xy_untouched() {
    let mut axes = [1., 2., 3., 4., 5., 0., 7., 8., 9.];
    rust_rotate_forward(&mut axes);
    assert_eq!(axes, [1., 2., 3., 4., 5., 0., 7., 8., 9.]);
    let mut axes = [1., 2., 3., 4., 5., 0., 7., 8., 9.];
    rust_rotate_inverse(&mut axes);
    assert_eq!(axes, [1., 2., 3., 4., 5., 0., 7., 8., 9.]);
}

#[test]
fn forward_uses_the_negated_c_angle() {
    // X=1, Y=0, C=90: forward is expected to be X=0, Y=-1.
    let mut axes = [1., 0., 0., 0., 0., 90., 0., 0., 0.];
    rust_rotate_forward(&mut axes);
    assert!(
        (axes[0]).abs() < 1e-12 && (axes[1] + 1.).abs() < 1e-12,
        "{axes:?}"
    );
    // C=-90: forward is X=0, Y=+1.
    let mut axes = [1., 0., 0., 0., 0., -90., 0., 0., 0.];
    rust_rotate_forward(&mut axes);
    assert!(
        (axes[0]).abs() < 1e-12 && (axes[1] - 1.).abs() < 1e-12,
        "{axes:?}"
    );
}

#[test]
fn inverse_uses_the_positive_c_angle() {
    // X=1, Y=0, C=90: inverse is expected to be X=0, Y=1.
    let mut axes = [1., 0., 0., 0., 0., 90., 0., 0., 0.];
    rust_rotate_inverse(&mut axes);
    assert!(
        (axes[0]).abs() < 1e-12 && (axes[1] - 1.).abs() < 1e-12,
        "{axes:?}"
    );
    // C=-90: inverse is X=0, Y=-1.
    let mut axes = [1., 0., 0., 0., 0., -90., 0., 0., 0.];
    rust_rotate_inverse(&mut axes);
    assert!(
        (axes[0]).abs() < 1e-12 && (axes[1] + 1.).abs() < 1e-12,
        "{axes:?}"
    );
}

#[test]
fn forward_rotation_matches_the_c_formula_for_all_angles() {
    let angles = [
        0., 1., -1., 30., -30., 45., -45., 90., -90., 180., -180., 270., -270., 360., -360., 720.,
        -720., 1080., 1e-12, -1e-12, 1e-9, -1e-9, 0.5, -0.5, 359.5, 123.456, -987.654,
    ];
    for angle in angles {
        let c_rad = -angle * core::f64::consts::PI / 180.;
        let joint_x = 1.7;
        let joint_y = -2.3;
        let mut axes = [joint_x, joint_y, 3., 4., 5., angle, 7., 8., 9.];
        rust_rotate_forward(&mut axes);
        let expected = [
            joint_x * c_rad.cos() - joint_y * c_rad.sin(),
            joint_x * c_rad.sin() + joint_y * c_rad.cos(),
        ];
        assert!(
            (axes[0] - expected[0]).abs() < 1e-12 && (axes[1] - expected[1]).abs() < 1e-12,
            "angle {angle}: {axes:?} != {expected:?}"
        );
    }
}

#[test]
fn inverse_rotation_matches_the_c_formula_for_all_angles() {
    let angles = [
        0., 1., -1., 30., -30., 45., -45., 90., -90., 180., -180., 270., -270., 360., -360., 720.,
        -720., 1080., 1e-12, -1e-12, 1e-9, -1e-9, 0.5, -0.5, 359.5, 123.456, -987.654,
    ];
    for angle in angles {
        let c_rad = angle * core::f64::consts::PI / 180.;
        let pos_x = 1.7;
        let pos_y = -2.3;
        let mut axes = [pos_x, pos_y, 3., 4., 5., angle, 7., 8., 9.];
        rust_rotate_inverse(&mut axes);
        let expected = [
            pos_x * c_rad.cos() - pos_y * c_rad.sin(),
            pos_x * c_rad.sin() + pos_y * c_rad.cos(),
        ];
        assert!(
            (axes[0] - expected[0]).abs() < 1e-12 && (axes[1] - expected[1]).abs() < 1e-12,
            "angle {angle}: {axes:?} != {expected:?}"
        );
    }
}

#[test]
fn nine_axes_pass_through_unchanged() {
    let joints = [1., 2., 3., 4., 5., 6., 7., 8., 9.];
    let mut axes = joints;
    rust_rotate_forward(&mut axes);
    assert_eq!(&axes[2..], &joints[2..]);
    let mut axes = joints;
    rust_rotate_inverse(&mut axes);
    assert_eq!(&axes[2..], &joints[2..]);
}

#[test]
fn round_trip_recovers_the_original_pose() {
    let angles = [
        0., 1., -1., 30., -30., 45., -45., 90., -90., 180., -180., 270., 360., -720., 1080., 1e-9,
    ];
    for angle in angles {
        let pose = [1.5, -2.25, 3., 4., 5., angle, 7., 8., 9.];
        let mut axes = pose;
        rust_rotate_forward(&mut axes);
        rust_rotate_inverse(&mut axes);
        for (a, b) in axes.iter().zip(pose) {
            assert!((a - b).abs() < 1e-9, "angle {angle}: {axes:?} != {pose:?}");
        }
    }
}

#[test]
fn extreme_angles_stay_finite() {
    let mut axes = [1., 2., 0., 0., 0., 1e6, 0., 0., 0.];
    rust_rotate_forward(&mut axes);
    assert!(axes[0].is_finite() && axes[1].is_finite());
    let mut axes = [1., 2., 0., 0., 0., -1e6, 0., 0., 0.];
    rust_rotate_inverse(&mut axes);
    assert!(axes[0].is_finite() && axes[1].is_finite());
}

#[test]
fn near_zero_degrees_behaves_like_small_rotation() {
    let mut axes = [1., 0., 0., 0., 0., 1e-12, 0., 0., 0.];
    rust_rotate_forward(&mut axes);
    let expected = -(1e-12 * core::f64::consts::PI / 180.);
    assert!((axes[0] - 1.).abs() <= 1e-15, "{axes:?}");
    assert!((axes[1] - expected).abs() <= 1e-15, "{axes:?}");
}
