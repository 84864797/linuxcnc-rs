// SPDX-License-Identifier: GPL-2.0-only
use linuxcnc_kinematics::*;

type BridgeTransform = extern "C" fn(&mut [f64; 9], &[f64; 1]);

const FORWARD: BridgeTransform = rust_bridge5_forward;
const INVERSE: BridgeTransform = rust_bridge5_inverse;

/// Independent reference: degrees are converted with the upstream TO_RAD
/// constant (PM_PI/180.) and the trig functions are the libm ones.
fn s2r(r: f64, t: f64, p: f64) -> [f64; 3] {
    let to_rad = std::f64::consts::PI / 180.0;
    let t = to_rad * t;
    let p = to_rad * p;
    [r * p.sin() * t.cos(), r * p.sin() * t.sin(), r * p.cos()]
}

fn expected_forward(joints: [f64; 9], pivot: f64) -> [f64; 9] {
    let r = s2r(pivot + joints[8], joints[5], 180.0 - joints[4]);
    [
        joints[0] + r[0],
        joints[1] + r[1],
        joints[2] + pivot + r[2],
        joints[3],
        joints[4],
        joints[5],
        joints[6],
        joints[7],
        joints[8],
    ]
}

fn expected_inverse(pose: [f64; 9], pivot: f64) -> [f64; 9] {
    let r = s2r(pivot + pose[8], pose[5], 180.0 - pose[4]);
    [
        pose[0] - r[0],
        pose[1] - r[1],
        pose[2] - pivot - r[2],
        pose[3],
        pose[4],
        pose[5],
        pose[6],
        pose[7],
        pose[8],
    ]
}

fn close(a: &[f64; 9], b: &[f64; 9], tolerance: f64) {
    for (x, y) in a.iter().zip(b) {
        assert!((x - y).abs() <= tolerance, "{a:?} != {b:?}");
    }
}

#[test]
fn zero_inputs_put_the_pivot_on_z() {
    // P=0, W=0, B=0, C=0: r=0, p=180 -> only the origin.
    let mut axes = [0.; 9];
    FORWARD(&mut axes, &[0.]);
    assert_eq!(axes, [0.; 9]);
    let mut axes = [0.; 9];
    INVERSE(&mut axes, &[0.]);
    assert_eq!(axes, [0.; 9]);
}

#[test]
fn b_zero_c_zero_subtracts_the_pivot_radius_from_z() {
    // p=180: sin(p)=0, cos(p)=-1 so rx=ry=0, rz=-r. With W=0, r=P.
    let joints = [10., 20., 30., 0., 0., 0., 0., 0., 0.];
    let pivot = 250.;
    let mut axes = joints;
    FORWARD(&mut axes, &[pivot]);
    assert!((axes[0] - 10.).abs() < 1e-12);
    assert!((axes[1] - 20.).abs() < 1e-12);
    assert!((axes[2] - 30.).abs() < 1e-12, "{axes:?}");
    let mut axes = joints;
    INVERSE(&mut axes, &[pivot]);
    assert!((axes[2] - 30.).abs() < 1e-12, "{axes:?}");
}

#[test]
fn b_90_c_0_extends_the_radius_along_x() {
    // p=90, t=0: sin(p)=1, cos(p)=0, cos(t)=1, sin(t)=0 -> (r, 0, 0).
    let joints = [10., 20., 30., 0., 90., 0., 0., 0., 5.];
    let pivot = 250.;
    let r = pivot + 5.;
    let mut axes = joints;
    FORWARD(&mut axes, &[pivot]);
    assert!((axes[0] - (10. + r)).abs() < 1e-12, "{axes:?}");
    assert!((axes[1] - 20.).abs() < 1e-12);
    assert!((axes[2] - (30. + pivot)).abs() < 1e-12);
    let mut axes = joints;
    INVERSE(&mut axes, &[pivot]);
    assert!((axes[0] - (10. - r)).abs() < 1e-12);
    assert!((axes[1] - 20.).abs() < 1e-12);
    assert!((axes[2] - (30. - pivot)).abs() < 1e-12);
}

#[test]
fn b_minus_90_c_0_cancels_x() {
    // p=270: sin(p)=-1, cos(p)=0 -> (-r, 0, 0).
    let joints = [10., 20., 30., 0., -90., 0., 0., 0., 0.];
    let pivot = 250.;
    let mut axes = joints;
    FORWARD(&mut axes, &[pivot]);
    assert!((axes[0] - (10. - pivot)).abs() < 1e-12, "{axes:?}");
    assert!((axes[1] - 20.).abs() < 1e-12);
    assert!((axes[2] - (30. + pivot)).abs() < 1e-9, "{axes:?}");
}

#[test]
fn b_90_c_90_extends_the_radius_along_y() {
    // p=90, t=90 -> (0, r, 0).
    let joints = [10., 20., 30., 0., 90., 90., 0., 0., 0.];
    let pivot = 250.;
    let mut axes = joints;
    FORWARD(&mut axes, &[pivot]);
    assert!((axes[0] - 10.).abs() < 1e-12, "{axes:?}");
    assert!((axes[1] - (20. + pivot)).abs() < 1e-12);
    assert!((axes[2] - (30. + pivot)).abs() < 1e-9, "{axes:?}");
}

#[test]
fn b_90_c_minus_90_negates_y() {
    let joints = [10., 20., 30., 0., 90., -90., 0., 0., 0.];
    let pivot = 250.;
    let mut axes = joints;
    FORWARD(&mut axes, &[pivot]);
    assert!((axes[0] - 10.).abs() < 1e-12, "{axes:?}");
    assert!((axes[1] - (20. - pivot)).abs() < 1e-12);
}

#[test]
fn b_180_and_minus_180_match() {
    // p=0 for B=180 and p=360 for B=-180: sin(p)=0, cos(p)=1 -> rz=+r.
    for b in [180., -180.] {
        let joints = [10., 20., 30., 0., b, 0., 0., 0., 0.];
        let pivot = 250.;
        let mut axes = joints;
        FORWARD(&mut axes, &[pivot]);
        assert!((axes[0] - 10.).abs() < 1e-9, "B={b}: {axes:?}");
        assert!((axes[1] - 20.).abs() < 1e-9, "B={b}: {axes:?}");
        assert!(
            (axes[2] - (30. + pivot + pivot)).abs() < 1e-9,
            "B={b}: {axes:?}"
        );
    }
}

#[test]
fn c_full_turns_and_multi_turn_angles_repeat() {
    let pivot = 250.;
    for c in [0., 360., -360., 720., -720., 1080.] {
        let joints = [3., -4., 5., 0., 40., c, 0., 0., 12.];
        let mut axes = joints;
        FORWARD(&mut axes, &[pivot]);
        close(&axes, &expected_forward(joints, pivot), 1e-9);
    }
}

#[test]
fn near_zero_angles_stay_finite() {
    let pivot = 250.;
    let joints = [1., 2., 3., 0., 1e-12, 1e-12, 0., 0., 4.];
    let mut axes = joints;
    FORWARD(&mut axes, &[pivot]);
    close(&axes, &expected_forward(joints, pivot), 1e-12);
    let mut axes = joints;
    INVERSE(&mut axes, &[pivot]);
    close(&axes, &expected_inverse(joints, pivot), 1e-12);
}

#[test]
fn signed_and_extreme_coordinates() {
    let pivot = 250.;
    for joints in [
        [1e-9, -1e-9, 1e-9, 0., 10., 20., 0., 0., 0.],
        [1e6, -1e6, 1e6, 0., 10., 20., 0., 0., 1e3],
        [-500., 500., -100., 0., -30., 45., 0., 0., -50.],
    ] {
        let mut f = joints;
        FORWARD(&mut f, &[pivot]);
        close(&f, &expected_forward(joints, pivot), 1e-6);
        let mut g = joints;
        INVERSE(&mut g, &[pivot]);
        close(&g, &expected_inverse(joints, pivot), 1e-6);
    }
}

#[test]
fn w_sign_and_pivot_length_combination() {
    let joints = [10., 20., 30., 0., 60., 30., 0., 0., -40.];
    for pivot in [0., 250., 123.5] {
        let mut axes = joints;
        FORWARD(&mut axes, &[pivot]);
        close(&axes, &expected_forward(joints, pivot), 1e-9);
        let mut axes = joints;
        INVERSE(&mut axes, &[pivot]);
        close(&axes, &expected_inverse(joints, pivot), 1e-9);
    }
}

#[test]
fn pivot_plus_w_zero_makes_the_offset_vanish() {
    // r = 0 so s2r returns the origin regardless of B and C.
    let pivot = 250.;
    let joints = [10., 20., 30., 0., 60., 30., 0., 0., -250.];
    let mut axes = joints;
    FORWARD(&mut axes, &[pivot]);
    assert_eq!(&axes[..2], &[10., 20.]);
    assert!((axes[2] - (30. + pivot)).abs() < 1e-12, "{axes:?}");
    let mut axes = joints;
    INVERSE(&mut axes, &[pivot]);
    assert_eq!(&axes[..2], &[10., 20.]);
    assert!((axes[2] - (30. - pivot)).abs() < 1e-12, "{axes:?}");
}

#[test]
fn pivot_length_changes_take_effect_on_the_next_call() {
    let joints = [1., 2., 3., 0., 45., 30., 0., 0., 10.];
    let mut previous = f64::NAN;
    for pivot in [0., 250., 400., -50., 1e4, 0.25] {
        let mut forward = joints;
        FORWARD(&mut forward, &[pivot]);
        close(&forward, &expected_forward(joints, pivot), 1e-9);
        assert_ne!(
            forward[0], previous,
            "pivot change must alter the forward result"
        );
        previous = forward[0];
        let mut inverse = joints;
        INVERSE(&mut inverse, &[pivot]);
        close(&inverse, &expected_inverse(joints, pivot), 1e-9);
    }
}

#[test]
fn optional_a_u_v_pass_through() {
    let joints = [1., 2., 3., 0.5, 4., 5., -6., 7., 8.];
    let pivot = 250.;
    for transform in [FORWARD, INVERSE] {
        let mut axes = joints;
        transform(&mut axes, &[pivot]);
        assert_eq!(&axes[3..], &[0.5, 4., 5., -6., 7., 8.]);
    }
}

#[test]
fn forward_then_inverse_recovers_the_joints() {
    let pivot = 250.;
    for joints in [
        [0., 0., 0., 0., 0., 0., 0., 0., 0.],
        [12., -5., 3., 0.5, 45., 30., -1., 2., 7.],
        [1e-9, -2e-9, 1., 0., -90., 120., 0., 0., 3.],
        [1234.5, -8765.5, 0.25, 0., 179., -179., 0., 0., -12.],
    ] {
        let mut axes = joints;
        FORWARD(&mut axes, &[pivot]);
        INVERSE(&mut axes, &[pivot]);
        close(&axes, &joints, 1e-6);
    }
}

#[test]
fn inverse_then_forward_recovers_the_pose() {
    let pivot = 250.;
    for pose in [
        [0., 0., 0., 0., 0., 0., 0., 0., 0.],
        [12., -5., 3., 0.5, 45., 30., -1., 2., 7.],
        [100., 200., 300., 0., -30., 270., 0., 0., -4.],
        [-1e3, 2e3, 3e3, 0., 90., -90., 0., 0., 0.],
    ] {
        let mut axes = pose;
        INVERSE(&mut axes, &[pivot]);
        FORWARD(&mut axes, &[pivot]);
        close(&axes, &pose, 1e-6);
    }
}
