// SPDX-License-Identifier: GPL-2.0-only
//! Local spiral approximation and planar machine limits from blendmath.c.
use super::{Blend, BlendConfig, EnqueueOps, Junction, Leg, Point, Record, read};
use crate::blend::tolerances;
use crate::geometry::{acos, add, cos, cross, dot, norm2, root, scale, sin, sub, unit};
use core::f64::consts::{FRAC_PI_2, PI};

const ANGLE_EPSILON: f64 = 1e-6;
const POSITION_EPSILON: f64 = 1e-12;

pub(super) struct BlendSeed {
    pub(super) limits: Blend,
    pub(super) junction: Junction,
    pub(super) max_angle_left: f64,
    pub(super) max_angle_right: f64,
}

struct ArcLimit {
    center: Point,
    radius: f64,
    convex: bool,
    angle: f64,
    secant: Point,
}

impl ArcLimit {
    fn at_joint(
        leg: &Leg, tangents: [Point; 2], point: Point, theta: f64, incoming: bool,
    ) -> Option<Self> {
        let Leg::Circle(circle, _) = leg else { return None };
        let (tangent, other) =
            if incoming { (tangents[0], tangents[1]) } else { (tangents[1], tangents[0]) };

        // Approximate the changing radius at the joint by a tangent circle.
        let center = add(scale(tangent, circle.spiral / circle.angle), circle.center);
        let radial = sub(point, center);
        let radius = root(norm2(radial));
        let convex = !incoming ^ (dot(radial, other) < 0.);
        let available =
            if incoming { circle.angle * 2. / 3. } else { circle.angle / 3. };
        let angle = available.min(if convex { theta } else { FRAC_PI_2 });
        let secant = if convex {
            if incoming {
                unit(sub(point, circle.at_angle(circle.angle - angle / 2.)?))?
            } else {
                unit(sub(circle.at_angle(angle / 2.)?, point))?
            }
        } else {
            tangent
        };
        Some(Self { center, radius, convex, angle, secant })
    }

    fn length(&self) -> f64 {
        if self.convex {
            (unsafe { sin(self.angle / 4.) }) * self.radius
        } else {
            self.angle * self.radius
        }
    }
}

fn plane_limit(normal: Point, bounds: Point) -> f64 {
    let [x, y, z] = core::array::from_fn(|axis| {
        let bound = bounds[axis];
        if bound == 0. {
            return 0.;
        }
        let mut projection = scale(normal, -normal[axis]);
        projection[axis] = (projection[axis] + 1.).abs().max(POSITION_EPSILON);
        bound / root(norm2(projection))
    });
    // Only axes with configured limits constrain motion in the plane.
    let mut limit = x.max(y).max(z);
    for (bound, extent) in bounds.into_iter().zip([x, y, z]) {
        if bound != 0. {
            limit = limit.min(extent);
        }
    }
    limit
}

impl EnqueueOps {
    pub(super) unsafe fn blend_seed(
        &self, records: [Record; 2], legs: [&Leg; 2], tangents: [Point; 2], config: &BlendConfig,
    ) -> Option<BlendSeed> {
        let [left, right] = records;
        let [left_leg, right_leg] = legs;
        let [from, to] = tangents;
        let theta = acos(-dot(from, to).clamp(-1., 1.)) / 2.;
        if theta < ANGLE_EPSILON || FRAC_PI_2 - theta < ANGLE_EPSILON {
            return None;
        }
        let normal = unit(sub(to, from))?;
        let binormal = unit(cross(from, to))?;
        if (1. - norm2(binormal)).abs() > root(POSITION_EPSILON) {
            return None;
        }
        let point = match legs {
            [_, Leg::Line(line)] => line.start,
            [Leg::Line(line), _] => line.end,
            [_, Leg::Circle(circle, _)] => circle.at_angle(0.)?,
        };
        let mut junction = Junction {
            point, normal, binormal, first: from, second: to, ..Junction::default()
        };
        let f = self.record;
        let left_nominal = read::<f64>(left, self.nominal_length);
        let right_nominal = read::<f64>(right, self.nominal_length);
        let left_is_arc = matches!(left_leg, Leg::Circle(_, _));
        let right_is_arc = matches!(right_leg, Leg::Circle(_, _));
        let mut trimmed_theta = theta;
        let (max_angle_left, l1) = if left_is_arc {
            let arc = ArcLimit::at_joint(left_leg, tangents, point, theta, true)?;
            junction.first = arc.secant;
            junction.center1 = arc.center;
            junction.radius1 = arc.radius;
            junction.convex1 = arc.convex as i32;
            if arc.convex {
                trimmed_theta = trimmed_theta.min(theta - arc.angle / 4.);
            }
            (arc.angle, arc.length())
        } else {
            (0., read::<f64>(left, f.target).min(left_nominal / 2.))
        };
        let (max_angle_right, l2) = if right_is_arc {
            let arc = ArcLimit::at_joint(right_leg, tangents, point, theta, false)?;
            junction.second = arc.secant;
            junction.center2 = arc.center;
            junction.radius2 = arc.radius;
            junction.convex2 = arc.convex as i32;
            if arc.convex {
                trimmed_theta = trimmed_theta.min(theta - arc.angle / 4.);
            }
            (arc.angle, arc.length())
        } else if left_is_arc {
            (0., right_nominal / 2.)
        } else {
            (0., read::<f64>(right, f.target) / 2.)
        };
        if left_is_arc && right_is_arc && trimmed_theta < PI / 12. {
            return None;
        }

        let phi = PI - trimmed_theta * 2.;
        let acceleration = plane_limit(binormal, config.accel);
        let planar_speed = plane_limit(binormal, config.velocity);
        // A line-to-line blend can use the altitude of the velocity triangle.
        let altitude_speed = if !left_is_arc && !right_is_arc {
            let cosine = cos(phi.min(PI * 0.49));
            let left_max = read::<f64>(left, f.maximum_velocity);
            let right_max = read::<f64>(right, f.maximum_velocity);
            let v1 = left_max.min(right_max / cosine);
            let v2 = right_max.min(left_max / cosine);
            let area = v1 * v2 / 2. * sin(phi);
            let base = root(norm2(sub(scale(to, v2), scale(from, v1))));
            2. * area / base
        } else {
            0.
        };
        let requested = f.programmed_speed(left, 1.).max(f.programmed_speed(right, 1.));
        let goal = f.programmed_speed(left, config.max_feed_scale)
            .max(f.programmed_speed(right, config.max_feed_scale))
            .min(altitude_speed.max(planar_speed));
        let (tolerance, _) = tolerances(
            read(left, f.tolerance), left_nominal, read(right, f.tolerance), right_nominal,
        );
        let limits = Blend {
            tolerance, l1, l2, requested, acceleration, theta: trimmed_theta, phi,
            normal_accel: acceleration * root(1. - 0.5 * 0.5),
            goal, ..Blend::default()
        };
        Some(BlendSeed { limits, junction, max_angle_left, max_angle_right })
    }
}
