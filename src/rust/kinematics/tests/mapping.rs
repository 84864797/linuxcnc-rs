// SPDX-License-Identifier: GPL-2.0-only
//! Tests for the coordinate-letter to joint mapping shared by kins_util.c.
use core::mem::{offset_of, size_of};
use linuxcnc_kinematics::mapping::*;

/// Expected mapping computed from the rules in the upstream comments:
/// each letter assigns the next joint index; spaces and tabs are skipped.
fn labels(coordinates: &str) -> Vec<Option<usize>> {
    let mut out = Vec::new();
    for byte in coordinates.bytes() {
        let axis = match byte {
            b'x' | b'X' => 0,
            b'y' | b'Y' => 1,
            b'z' | b'Z' => 2,
            b'a' | b'A' => 3,
            b'b' | b'B' => 4,
            b'c' | b'C' => 5,
            b'u' | b'U' => 6,
            b'v' | b'V' => 7,
            b'w' | b'W' => 8,
            b' ' | b'\t' => continue,
            _ => panic!("unexpected letter"),
        };
        out.push(Some(axis));
    }
    out
}

fn first_joint(letters: &[Option<usize>], axis: usize) -> Option<usize> {
    letters.iter().position(|&l| l == Some(axis))
}

fn map_of(
    coordinates: &str,
    max_joints: i32,
    allow_duplicates: bool,
) -> (AxisMap, [i32; MAX_JOINTS]) {
    let mut map = AxisMap::new();
    let mut axes = [-1i32; MAX_JOINTS];
    map.map_coordinates(
        coordinates.as_bytes(),
        max_joints,
        allow_duplicates,
        &mut axes,
    )
    .unwrap_or_else(|error| panic!("{coordinates}: {error:?}"));
    (map, axes)
}

#[test]
fn layout_matches_the_c_struct() {
    // struct kins_map in src/emc/kinematics/kins_util.c
    assert_eq!(size_of::<AxisMap>(), 152);
    assert_eq!(core::mem::align_of::<AxisMap>(), 4);
    assert_eq!(offset_of!(AxisMap, principal), 0);
    assert_eq!(offset_of!(AxisMap, joint_axis), 36);
    assert_eq!(offset_of!(AxisMap, configured), 100);
    assert_eq!(offset_of!(AxisMap, njoints), 104);
    assert_eq!(offset_of!(AxisMap, initialized), 108);
    assert_eq!(offset_of!(AxisMap, used_len), 112);
    assert_eq!(offset_of!(AxisMap, used), 116);
    assert_eq!(MAX_JOINTS, 16);
    assert_eq!(AXES, 9);
}

#[test]
fn fresh_map_is_not_initialized() {
    let map = AxisMap::new();
    assert_eq!(map.initialized, 0);
    assert_eq!(map.axis_mask(16), 0);
    assert!(map.joints_to_pose(16, &[1.; 16], &mut [0.; 9]).is_none());
    assert!(!map.pose_to_joints(16, &[1.; 9], &mut [0.; 16]));
}

#[test]
fn xyz_maps_three_joints_in_order() {
    let (map, axes) = map_of("XYZ", 16, true);
    assert_eq!(&axes[..4], &[0, 1, 2, -1]);
    assert_eq!(&map.principal[..3], &[0, 1, 2]);
    assert_eq!(&map.joint_axis[..3], &[0, 1, 2]);
    assert_eq!(map.njoints, 3);
    assert_eq!(map.initialized, 1);
    let mut pose = [0.; 9];
    let mask = map
        .joints_to_pose(
            16,
            &[
                10., 20., 30., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.,
            ],
            &mut pose,
        )
        .unwrap();
    assert_eq!(mask, 0b111);
    assert_eq!(&pose[..3], &[10., 20., 30.]);
}

#[test]
fn xz_lathe_maps_only_x_and_z() {
    let (map, axes) = map_of("XZ", 16, true);
    assert_eq!(&axes[..3], &[0, 2, -1]);
    assert_eq!(map.principal[1], -1);
    assert_eq!(map.axis_mask(16), 0b101);
}

#[test]
fn four_and_five_axis_configurations() {
    let (map, _) = map_of("XYZAC", 16, true);
    assert_eq!(&map.principal[..6], &[0, 1, 2, 3, -1, 4]);
    let (map, _) = map_of("XYZBC", 16, true);
    assert_eq!(&map.principal[..6], &[0, 1, 2, -1, 3, 4]);
    let (map, _) = map_of("XYZBCW", 16, true);
    assert_eq!(&map.principal[..9], &[0, 1, 2, -1, 3, 4, -1, -1, 5]);
}

#[test]
fn full_nine_axis_mapping() {
    let (map, axes) = map_of("XYZABCUVW", 16, true);
    assert_eq!(&axes[..9], &[0, 1, 2, 3, 4, 5, 6, 7, 8]);
    assert_eq!(map.principal, [0, 1, 2, 3, 4, 5, 6, 7, 8]);
    assert_eq!(map.configured, 0x1ff);
}

#[test]
fn custom_order_puts_x_on_a_later_joint() {
    for coords in ["ZYX", "ZXY", "YXZ"] {
        let (map, axes) = map_of(coords, 16, true);
        let expected = labels(coords);
        for (axis, &letter) in expected.iter().enumerate() {
            assert_eq!(
                axes[axis],
                letter.map(|l| l as i32).unwrap_or(-1),
                "{coords}"
            );
        }
        for axis in 0..3 {
            let principal = first_joint(&expected, axis).unwrap();
            assert_eq!(map.principal[axis], principal as i32, "{coords}");
        }
    }
}

#[test]
fn mixed_case_and_whitespace_follow_the_same_letters() {
    let upper = map_of("XYZ", 16, true).0;
    let mixed = map_of("xYz", 16, true).0;
    let spaced = map_of("X Y\tZ", 16, true).0;
    for map in [&mixed, &spaced] {
        assert_eq!(map.principal, upper.principal);
        assert_eq!(map.joint_axis, upper.joint_axis);
        assert_eq!(map.joint_axis, upper.joint_axis);
    }
}

#[test]
fn duplicate_joints_expand_from_the_principal() {
    // coordinates=XYYZ: joint 0 X, joint 1 Y (principal), joint 2 Y, joint 3 Z.
    let (map, axes) = map_of("XYYZ", 16, true);
    assert_eq!(&axes[..4], &[0, 1, 1, 2]);
    assert_eq!(map.principal[0], 0);
    assert_eq!(map.principal[1], 1);
    assert_eq!(map.principal[2], 3);
    assert_eq!(&map.joint_axis[1..3], &[1, 1]);

    let joints = [
        10., 20., 21., 30., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.,
    ];
    let mut pose = [999.; 9];
    let mask = map.joints_to_pose(16, &joints, &mut pose).unwrap();
    assert_eq!(mask, 0b111);
    assert_eq!(&pose[..3], &[10., 20., 30.]);
    assert_eq!(&pose[3..], &[999.; 6]);

    let mut out = [-9999.; 16];
    assert!(map.pose_to_joints(16, &[10., 20., 30., 0., 0., 0., 0., 0., 0.], &mut out));
    assert_eq!(&out[..4], &[10., 20., 20., 30.]);
    assert_eq!(&out[4..], &[-9999.; 12]);
}

#[test]
fn xx_uses_the_first_x_as_principal() {
    let (map, axes) = map_of("XXYZ", 16, true);
    assert_eq!(&axes[..4], &[0, 0, 1, 2]);
    assert_eq!(map.principal[0], 0);
    assert_eq!(&map.joint_axis[..2], &[0, 0]);
    let joints = [
        1., 2., 3., 4., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.,
    ];
    let mut pose = [0.; 9];
    map.joints_to_pose(16, &joints, &mut pose).unwrap();
    assert_eq!(&pose[..3], &[1., 3., 4.]);
    let mut out = [0.; 16];
    map.pose_to_joints(16, &[7., 8., 9., 0., 0., 0., 0., 0., 0.], &mut out);
    assert_eq!(&out[..4], &[7., 7., 8., 9.]);
}

#[test]
fn multiple_duplicate_letters_and_non_contiguous_duplicates() {
    // XYYZZ: X0 Y1 Y2 Z3 Z4; principal Y=1, Z=3.
    let (map, _) = map_of("XYYZZ", 16, true);
    assert_eq!(&map.principal[..3], &[0, 1, 3]);
    assert_eq!(&map.joint_axis[1..3], &[1, 1]);
    assert_eq!(&map.joint_axis[3..5], &[2, 2]);
    // XYZY: Z at 2, Y again at 3 (not adjacent to its first Y at 1).
    let (map, axes) = map_of("XYZY", 16, true);
    assert_eq!(&axes[..4], &[0, 1, 2, 1]);
    assert_eq!(map.principal[1], 1);
    assert_eq!(&map.joint_axis[..4], &[0, 1, 2, 1]);
    let mut pose = [0.; 9];
    map.joints_to_pose(
        16,
        &[
            1., 2., 3., 4., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.,
        ],
        &mut pose,
    )
    .unwrap();
    assert_eq!(&pose[..3], &[1., 2., 3.]);
    let mut out = [0.; 16];
    map.pose_to_joints(16, &[1., 2., 3., 0., 0., 0., 0., 0., 0.], &mut out);
    assert_eq!(&out[..4], &[1., 2., 3., 2.]);
}

#[test]
fn duplicates_are_rejected_when_not_allowed() {
    let mut map = AxisMap::new();
    let mut axes = [-1; MAX_JOINTS];
    assert_eq!(
        map.map_coordinates(b"XYYZ", 16, false, &mut axes),
        Err(MapError::Duplicates(1))
    );
    assert_eq!(map.initialized, 0);
    // Case variations are the same letter for duplicate counting.
    let mut map = AxisMap::new();
    assert_eq!(
        map.map_coordinates(b"xX", 16, false, &mut axes),
        Err(MapError::Duplicates(0))
    );
}

#[test]
fn unmapped_axes_keep_the_caller_values() {
    let (map, _) = map_of("XYZ", 16, true);
    let joints = [
        11., 22., 33., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.,
    ];
    let mut pose = [111., 222., 333., 444., 555., 666., 777., 888., 999.];
    let mask = map.joints_to_pose(16, &joints, &mut pose).unwrap();
    assert_eq!(mask, 0b111);
    assert_eq!(&pose[..3], &[11., 22., 33.]);
    assert_eq!(&pose[3..], &[444., 555., 666., 777., 888., 999.]);
}

#[test]
fn unmapped_joints_keep_the_caller_values() {
    let (map, _) = map_of("XYZ", 16, true);
    let mut out = [-9999.; 16];
    assert!(map.pose_to_joints(16, &[1., 2., 3., 4., 5., 6., 7., 8., 9.], &mut out));
    assert_eq!(&out[..3], &[1., 2., 3.]);
    assert_eq!(&out[3..], &[-9999.; 13]);
}

#[test]
fn effective_limit_hides_joints_above_max_joints() {
    let (map, _) = map_of("XYYZ", 16, true);
    let joints = [
        10., 20., 21., 30., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.,
    ];
    // max_joints=2: only joints 0 and 1 are visible -> X and Y.
    let mut pose = [999.; 9];
    let mask = map.joints_to_pose(2, &joints, &mut pose).unwrap();
    assert_eq!(mask, 0b011);
    assert_eq!(&pose[..3], &[10., 20., 999.]);
    let mut out = [-1.; 16];
    assert!(map.pose_to_joints(2, &[1., 2., 3., 4., 5., 6., 7., 8., 9.], &mut out));
    assert_eq!(&out[..4], &[1., 2., -1., -1.]);
    // max_joints above the capacity is clamped to 16.
    assert_eq!(map.joints_to_pose(64, &joints, &mut pose), Some(0b111));
    assert_eq!(map.axis_mask(64), 0b111);
    // A non-positive limit maps nothing.
    let mut pose = [999.; 9];
    assert_eq!(map.joints_to_pose(0, &joints, &mut pose), Some(0));
    assert_eq!(map.axis_mask(-1), 0);
}

#[test]
fn invalid_inputs_are_rejected() {
    // Each invalid input gets a fresh map: a failed parse already stored the
    // coordinates string, so a different string afterwards is "altered".
    let cases: [(&[u8], MapError); 6] = [
        (b"XYZ?", MapError::BadChar(b'?')),
        (b"XYZq", MapError::BadChar(b'q')),
        // Trailing whitespace leaves nothing found, as in the C loop.
        (b"XY ", MapError::Missing),
        (b"   ", MapError::Missing),
        (b"", MapError::Missing),
        (&[b'X'; MAX_COORDINATES_CHARS + 1], MapError::TooLong),
    ];
    for (coordinates, expected) in cases {
        let mut map = AxisMap::new();
        let mut axes = [-1; MAX_JOINTS];
        assert_eq!(
            map.map_coordinates(coordinates, 16, true, &mut axes),
            Err(expected),
            "{:?}",
            String::from_utf8_lossy(coordinates)
        );
        assert_eq!(map.initialized, 0);
    }
    for bad in [0i32, -1, 17, 32] {
        let mut map = AxisMap::new();
        let mut axes = [-1; MAX_JOINTS];
        assert_eq!(
            map.map_coordinates(b"XYZABCUVW", bad, true, &mut axes),
            Err(MapError::BadMaxJoints),
            "max_joints={bad}"
        );
    }
}

#[test]
fn too_many_coordinates_do_not_write_past_the_array() {
    // 17 letters with max_joints=16: the C version wrote axis_idx_for_jno[16]
    // before rejecting the input; Rust rejects before any write. The 16
    // earlier letters are still visible in the caller's array, as in C.
    let mut map = AxisMap::new();
    let mut axes = [-1; MAX_JOINTS];
    let coords = b"XYZABCUVWXYZABCUV";
    assert_eq!(coords.len(), 17);
    assert_eq!(
        map.map_coordinates(coords, 16, true, &mut axes),
        Err(MapError::TooMany)
    );
    assert_eq!(map.initialized, 0);
    assert_eq!(&axes[..], &[0, 1, 2, 3, 4, 5, 6, 7, 8, 0, 1, 2, 3, 4, 5, 6]);
    // 8 letters with max_joints=8 is fine, 9 letters is too many.
    let mut map = AxisMap::new();
    let mut axes = [-1; MAX_JOINTS];
    assert!(map.map_coordinates(b"XYZABCUV", 8, true, &mut axes).is_ok());
    let mut map = AxisMap::new();
    let mut axes = [-1; MAX_JOINTS];
    assert_eq!(
        map.map_coordinates(b"XYZABCUVW", 8, true, &mut axes),
        Err(MapError::TooMany)
    );
}

#[test]
fn used_coordinates_must_match_case_insensitively() {
    let mut map = AxisMap::new();
    let mut axes = [-1; MAX_JOINTS];
    assert!(map.map_coordinates(b"XYYZ", 16, true, &mut axes).is_ok());
    assert_eq!(&map.used[..5], b"XYYZ\0");
    assert_eq!(map.used_len, 4);
    // Same string again and a case variant are accepted.
    assert!(map.map_coordinates(b"XYYZ", 16, true, &mut axes).is_ok());
    assert!(map.map_coordinates(b"xyyz", 16, true, &mut axes).is_ok());
    assert_eq!(map.used_len, 4);
    // A different mapping is rejected and the old one keeps working.
    assert_eq!(
        map.map_coordinates(b"XYZ", 16, true, &mut axes),
        Err(MapError::Altered)
    );
    let joints = [
        10., 20., 21., 30., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.,
    ];
    let mut pose = [0.; 9];
    assert_eq!(map.joints_to_pose(16, &joints, &mut pose), Some(0b111));
}

#[test]
fn failed_parse_records_used_but_not_the_mapping() {
    // Matches the C order: the coordinates string is stored before the
    // per-letter checks, so a later different string is rejected.
    let mut map = AxisMap::new();
    let mut axes = [-1; MAX_JOINTS];
    assert_eq!(
        map.map_coordinates(b"XYZQ", 16, true, &mut axes),
        Err(MapError::BadChar(b'Q'))
    );
    assert_eq!(&map.used[..5], b"XYZQ\0");
    assert_eq!(map.initialized, 0);
    assert_eq!(
        map.map_coordinates(b"XYZ", 16, true, &mut axes),
        Err(MapError::Altered)
    );
    // The same string may be retried and then succeeds.
    assert!(map.map_coordinates(b"XYZQ", 16, true, &mut axes).is_err());
}

#[test]
fn error_after_setup_keeps_the_existing_mapping() {
    let mut map = AxisMap::new();
    let mut axes = [-1; MAX_JOINTS];
    assert!(map.map_coordinates(b"XYZ", 16, true, &mut axes).is_ok());
    let joints = [
        1., 2., 3., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.,
    ];
    let mut pose = [0.; 9];
    assert_eq!(map.joints_to_pose(16, &joints, &mut pose), Some(0b111));
    // A re-init with a lower limit fails, but the mapping is unchanged.
    assert_eq!(
        map.map_coordinates(b"XYZ", 2, true, &mut axes),
        Err(MapError::TooMany)
    );
    assert_eq!(map.initialized, 1);
    let mut pose = [0.; 9];
    assert_eq!(map.joints_to_pose(16, &joints, &mut pose), Some(0b111));
}

#[test]
fn empty_coordinates_do_not_record_used() {
    // The C code stores "" with strcpy, leaving used_coordinates[0] == 0, so
    // the next string is accepted as the first one.
    let mut map = AxisMap::new();
    let mut axes = [-1; MAX_JOINTS];
    assert_eq!(
        map.map_coordinates(b"", 16, true, &mut axes),
        Err(MapError::Missing)
    );
    assert_eq!(map.used_len, 0);
    assert!(map.map_coordinates(b"XYZ", 16, true, &mut axes).is_ok());
}

#[test]
fn extern_c_entry_points_handle_null_pointers() {
    let mut axes = [-1; MAX_JOINTS];
    let mut map = AxisMap::new();
    let mut detail = 0;
    unsafe {
        assert_eq!(
            rust_kins_map_parse(
                core::ptr::null(),
                3,
                16,
                1,
                axes.as_mut_ptr(),
                &mut map,
                &mut detail
            ),
            MAP_ERR_INVALID_ARGUMENT
        );
        assert_eq!(
            rust_kins_map_parse(
                b"XYZ".as_ptr(),
                3,
                16,
                1,
                core::ptr::null_mut(),
                &mut map,
                &mut detail
            ),
            MAP_ERR_INVALID_ARGUMENT
        );
        assert_eq!(
            rust_kins_map_parse(
                b"XYZ".as_ptr(),
                3,
                16,
                1,
                axes.as_mut_ptr(),
                core::ptr::null_mut(),
                &mut detail
            ),
            MAP_ERR_INVALID_ARGUMENT
        );
        assert_eq!(
            rust_kins_map_parse(
                b"XYZ".as_ptr(),
                -1,
                16,
                1,
                axes.as_mut_ptr(),
                &mut map,
                &mut detail
            ),
            MAP_ERR_INVALID_ARGUMENT
        );
        assert_eq!(
            rust_kins_joints_to_pose(
                core::ptr::null(),
                16,
                [0.; 16].as_ptr(),
                [0.; 9].as_mut_ptr()
            ),
            -1
        );
        assert_eq!(
            rust_kins_pose_to_joints(
                core::ptr::null(),
                16,
                [0.; 9].as_ptr(),
                [0.; 16].as_mut_ptr()
            ),
            -1
        );
        assert_eq!(rust_kins_axis_mask(core::ptr::null(), 16), 0);
    }
}

#[test]
fn extern_c_entry_points_parse_and_map() {
    let mut map = AxisMap::new();
    let mut axes = [-1; MAX_JOINTS];
    let mut detail = 0;
    let coords = b"XYYZ";
    let result = unsafe {
        rust_kins_map_parse(
            coords.as_ptr(),
            coords.len() as i32,
            16,
            1,
            axes.as_mut_ptr(),
            &mut map,
            &mut detail,
        )
    };
    assert_eq!(result, MAP_OK);
    assert_eq!(&axes[..4], &[0, 1, 1, 2]);
    assert_eq!(map.initialized, 1);

    let joints = [
        10., 20., 21., 30., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0., 0.,
    ];
    let mut pose = [-1.; 9];
    let mask = unsafe { rust_kins_joints_to_pose(&map, 16, joints.as_ptr(), pose.as_mut_ptr()) };
    assert_eq!(mask, 0b111);
    assert_eq!(&pose[..3], &[10., 20., 30.]);
    assert_eq!(unsafe { rust_kins_axis_mask(&map, 16) }, 0b111);

    let mut out = [-9999.; 16];
    let pose_in = [10., 20., 30., 0., 0., 0., 0., 0., 0.];
    assert_eq!(
        unsafe { rust_kins_pose_to_joints(&map, 16, pose_in.as_ptr(), out.as_mut_ptr()) },
        0
    );
    assert_eq!(&out[..4], &[10., 20., 20., 30.]);
    assert_eq!(&out[4..], &[-9999.; 12]);
}

#[test]
fn extern_c_entry_points_return_error_details() {
    let mut map = AxisMap::new();
    let mut axes = [-1; MAX_JOINTS];
    let mut detail = -1;
    let bad = b"XYQ";
    assert_eq!(
        unsafe {
            rust_kins_map_parse(
                bad.as_ptr(),
                bad.len() as i32,
                16,
                1,
                axes.as_mut_ptr(),
                &mut map,
                &mut detail,
            )
        },
        MAP_ERR_BAD_CHAR
    );
    assert_eq!(detail, b'Q' as i32);
    // The failed map is not initialized, so the transform entry points fail.
    let joints = [0.; 16];
    let mut pose = [0.; 9];
    assert_eq!(
        unsafe { rust_kins_joints_to_pose(&map, 16, joints.as_ptr(), pose.as_mut_ptr()) },
        -1
    );
    let mut out = [0.; 16];
    assert_eq!(
        unsafe { rust_kins_pose_to_joints(&map, 16, pose.as_ptr(), out.as_mut_ptr()) },
        -1
    );
    assert_eq!(unsafe { rust_kins_axis_mask(&map, 16) }, 0);

    let mut map = AxisMap::new();
    let dup = b"XYY";
    assert_eq!(
        unsafe {
            rust_kins_map_parse(
                dup.as_ptr(),
                dup.len() as i32,
                16,
                0,
                axes.as_mut_ptr(),
                &mut map,
                &mut detail,
            )
        },
        MAP_ERR_DUPLICATES
    );
    assert_eq!(detail, 1);

    let mut map = AxisMap::new();
    let altered = b"XYZ";
    assert!(
        unsafe {
            rust_kins_map_parse(
                b"XYZ".as_ptr(),
                3,
                16,
                1,
                axes.as_mut_ptr(),
                &mut map,
                &mut detail,
            )
        } == MAP_OK
    );
    assert_eq!(
        unsafe {
            rust_kins_map_parse(
                altered.as_ptr(),
                altered.len() as i32,
                16,
                1,
                axes.as_mut_ptr(),
                &mut map,
                &mut detail,
            )
        },
        MAP_OK
    );
    let other = b"XZY";
    assert_eq!(
        unsafe {
            rust_kins_map_parse(
                other.as_ptr(),
                other.len() as i32,
                16,
                1,
                axes.as_mut_ptr(),
                &mut map,
                &mut detail,
            )
        },
        MAP_ERR_ALTERED
    );
}
