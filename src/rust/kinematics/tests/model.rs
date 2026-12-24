// SPDX-License-Identifier: GPL-2.0-only
use linuxcnc_kinematics::*;

type Transform = extern "C" fn(&mut [f64; 9], &[f64; 7]);

#[test]
fn both_directions_preserve_all_axes() {
    let angles = [
        -721., -360., -180., -90., -45., -1e-12, 0., 1e-12, 45., 90., 180., 360., 721.,
    ];
    for (f, g) in [
        (trt_ac_forward as Transform, trt_ac_inverse as Transform),
        (trt_bc_forward, trt_bc_inverse),
    ] {
        for tilt in angles {
            for c in angles {
                for params in [[0.; 7], [13., -1., 2., -5., 4., 10., 33.]] {
                    let point = [2., -3., 4.5, tilt, -tilt, c, -6., 7., 5.];
                    for (first, second) in [(f, g), (g, f)] {
                        let mut actual = point;
                        first(&mut actual, &params);
                        assert_eq!(&actual[3..], &point[3..]);
                        second(&mut actual, &params);
                        for (a, b) in actual.into_iter().zip(point) {
                            assert!((a - b).abs() < 1e-9, "{actual:?} != {point:?}");
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn tool_length_follows_table_tilt() {
    let mut params = [0.; 7];
    params[6] = 10.;
    for (f, x, y) in [
        (trt_ac_forward as Transform, 0., -10.),
        (trt_bc_forward, 10., 0.),
    ] {
        let mut p = [0.; 9];
        p[3] = 90.;
        p[4] = 90.;
        f(&mut p, &params);
        assert!((p[0] - x).abs() < 1e-12 && (p[1] - y).abs() < 1e-12 && (p[2] - 10.).abs() < 1e-12);
    }
}
