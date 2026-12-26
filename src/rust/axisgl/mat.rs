//! Column-major 4x4 OpenGL matrix math matching the GL double matrix stack.
//! Preserves the exact operation order of the original Python/Tk GL code.

pub type Mat4 = [f64; 16];

pub const fn identity() -> Mat4 {
    [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
}

pub fn multiply(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut out = [0.0; 16];
    for i in 0..4 {
        for j in 0..4 {
            out[i * 4 + j] = a[j] * b[i * 4]
                + a[4 + j] * b[i * 4 + 1]
                + a[8 + j] * b[i * 4 + 2]
                + a[12 + j] * b[i * 4 + 3];
        }
    }
    out
}

pub fn translation(x: f64, y: f64, z: f64) -> Mat4 {
    let mut m = identity();
    m[12] = x;
    m[13] = y;
    m[14] = z;
    m
}

pub fn rotation(angle: f64, x: f64, y: f64, z: f64) -> Mat4 {
    let len = (x * x + y * y + z * z).sqrt();
    if len == 0.0 {
        return identity();
    }
    let (x, y, z) = (x / len, y / len, z / len);
    let r = angle * std::f64::consts::PI / 180.0;
    let (c, s) = (r.cos(), r.sin());
    let t = 1.0 - c;
    [
        t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0,
        t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0,
        t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
}

pub fn scale(x: f64, y: f64, z: f64) -> Mat4 {
    let mut m = identity();
    m[0] = x;
    m[5] = y;
    m[10] = z;
    m
}

pub fn perspective(fovy: f64, aspect: f64, znear: f64, zfar: f64) -> Mat4 {
    let f = 1.0 / (fovy * std::f64::consts::PI / 360.0).tan();
    let mut m = [0.0; 16];
    m[0] = f / aspect;
    m[5] = f;
    m[10] = (zfar + znear) / (znear - zfar);
    m[11] = -1.0;
    m[14] = 2.0 * zfar * znear / (znear - zfar);
    m
}

pub fn look_at(eye: [f64; 3], center: [f64; 3], up: [f64; 3]) -> Mat4 {
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let norm = |a: [f64; 3]| {
        let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        [a[0] / l, a[1] / l, a[2] / l]
    };
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

    let f = norm(sub(center, eye));
    let s = norm(cross(f, up));
    let u = cross(s, f);
    [
        s[0], u[0], -f[0], 0.0,
        s[1], u[1], -f[1], 0.0,
        s[2], u[2], -f[2], 0.0,
        -dot(s, eye), -dot(u, eye), dot(f, eye), 1.0,
    ]
}

pub fn pick_matrix(x: f64, y: f64, width: f64, height: f64, viewport: [i64; 4]) -> Mat4 {
    let vp_w = viewport[2] as f64;
    let vp_h = viewport[3] as f64;
    if vp_w <= 0.0 || vp_h <= 0.0 {
        return identity();
    }
    let tile_w = width / vp_w;
    let tile_h = height / vp_h;
    let sx = (vp_w - 2.0 * (x - viewport[0] as f64)) / width;
    let sy = (vp_h - 2.0 * (y - viewport[1] as f64)) / height;
    multiply(&translation(sx, sy, 0.0), &scale(tile_w, tile_h, 1.0))
}
