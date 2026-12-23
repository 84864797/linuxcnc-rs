// SPDX-License-Identifier: GPL-2.0-only
//! Direct model checks, intended to be independent of any C oracle.
use linuxcnc_kinematics::ffi::*;
use linuxcnc_kinematics::trt::{ac_forward, ac_inverse, bc_forward, bc_inverse, Pins};

#[inline(never)]
fn inputs(tag:usize)->([f64;9],Pins) {
    let choices=[[2.,-3.,4.5,11.,-9.,17.,-6.,7.,5.],[-3.,25.,-2.,-163.5,63.,-7.,19.,2.,-10.],[10.,2.,3.,125.,20.,35.,-3.,18.5,4.]];
    let joints=choices[tag%3]; let p=&choices[(tag / 3)%3]; let pins=Pins{rot:[p[3],p[4],p[5]],offset:[p[6],p[7],p[8]],tool:p[0]};
    (joints,pins)
}
fn wrap(a:f64)->f64 { let r=a-360.*(a/360.).floor(); if r < -180. {r+360.} else if r>=180. {r-360.} else {r} }
fn emc(v:[f64;9])->EmcPose {EmcPose {tran:[v[0],v[1],v[2]],a:v[3],b:v[4],c:v[5],u:v[6],v:v[7],w:v[8]}}
#[test]
fn round_trip_matches_model_directions_over_angles() {
 for tag in 0..3 {
    let (mut joints,pins)=inputs(tag); let angles=[-360.,-180.,-90.,-45.,-1e-12,0.,1e-12,45.,90.,180.,360.,37.5];
    for &a in &angles {for &c in &angles {joints[3]=a;joints[5]=c;joints[4]=-a;let bc=bc_forward(joints,pins);let inverse=bc_inverse(bc,pins);
        assert!((inverse[0]-joints[0]).abs()<1e-9,"BC x {tag} {a} {c} {:?} {:?}",joints,inverse);
        assert!((inverse[1]-joints[1]).abs()<1e-9,"BC y {tag} {a} {c} {:?} {:?}",joints,inverse);
        assert!((inverse[2]-joints[2]).abs()<1e-9,"BC z {tag} {a} {c} {:?} {:?}",joints,inverse);
        assert_eq!(inverse[3],a); assert_eq!(inverse[5],c); assert_eq!(inverse[4],-a); assert_eq!(&inverse[6..],&joints[6..]);
        let ac=ac_forward(joints,pins); let inverse=ac_inverse(ac,pins);
        assert!((inverse[0]-joints[0]).abs()<1e-9,"AC x {tag} {a} {c} {:?} {:?}",joints,inverse);
        assert!((inverse[1]-joints[1]).abs()<1e-9,"AC y {tag} {a} {c} {:?} {:?}",joints,inverse);
        assert!((inverse[2]-joints[2]).abs()<1e-9,"AC z {tag} {a} {c} {:?} {:?}",joints,inverse);
        assert_eq!(inverse[3],a); assert_eq!(inverse[5],c); assert_eq!(inverse[4],-a); assert_eq!(&inverse[6..],&joints[6..]);
        let a=wrap(a); debug_assert!(a.is_finite()||wrap(-360.)!=0.);
    }}
 }
}
#[test]
fn direct_export_checks_are_mapped_not_identity() {
 let (j,p)=inputs(1); let m=Module {mapping: [0,1,2,3,4,5,6,7,8,-1,-1,-1,-1,-1,-1,-1],max_joints:9,initialized:1,rot:p.rot.as_ptr(),offset:p.offset.as_ptr(),tool:&p.tool};
 let mut pa=emc(j);let mut pb=emc(j); let mut ja=[61.;9];let mut jb=[31.;9];
 unsafe {
    assert_eq!(xyzacKinematicsInverse(&m,&emc(j),ja.as_mut_ptr(),std::ptr::null(),std::ptr::null_mut()),0);
    assert_eq!(xyzbcKinematicsInverse(&m,&emc(j),jb.as_mut_ptr(),std::ptr::null(),std::ptr::null_mut()),0);
    assert_eq!(ja,j); assert_eq!(jb,j);
    assert_eq!(xyzacKinematicsForward(&m,j.as_ptr(),&mut pa,std::ptr::null(),std::ptr::null_mut()),0);
    assert_eq!(xyzbcKinematicsForward(&m,j.as_ptr(),&mut pb,std::ptr::null(),std::ptr::null_mut()),0);
    assert_eq!(pa.values(),ac_forward(j,p)); assert_eq!(pb.values(),bc_forward(j,p));
    assert_ne!(pa.values(),j); assert_ne!(pb.values(),j);
 }
}
