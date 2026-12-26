//! Port of `glnav.py` `GlNavBase` state and `axis.py` mouse-selection state.
//! Floating-point expressions and evaluation order mirror the original Python.

use crate::mat::Mat4;

/// Fixed C ABI layout shared with `lib/python/axisgl.py` (48 f64 slots).
pub const STATE_LEN: usize = 48;
pub const IDX_XMOUSE: usize = 0;
pub const IDX_YMOUSE: usize = 1;
pub const IDX_XCENTER: usize = 2;
pub const IDX_YCENTER: usize = 3;
pub const IDX_ZCENTER: usize = 4;
pub const IDX_R_BACK: usize = 5;
pub const IDX_G_BACK: usize = 6;
pub const IDX_B_BACK: usize = 7;
pub const IDX_DISTANCE: usize = 8;
pub const IDX_FOVY: usize = 9;
pub const IDX_NEAR: usize = 10;
pub const IDX_FAR: usize = 11;
pub const IDX_PERSPECTIVE: usize = 12;
pub const IDX_LAT: usize = 13;
pub const IDX_LON: usize = 14;
pub const IDX_MINLAT: usize = 15;
pub const IDX_MAXLAT: usize = 16;
pub const IDX_TOTALX: usize = 17;
pub const IDX_TOTALY: usize = 18;
pub const IDX_Y0: usize = 19;
pub const IDX_ORIGINAL_ZOOM: usize = 20;
pub const IDX_MODELVIEW: usize = 21;

#[derive(Clone, Debug)]
pub struct NavState {
    pub xmouse: f64,
    pub ymouse: f64,
    pub xcenter: f64,
    pub ycenter: f64,
    pub zcenter: f64,
    pub r_back: f64,
    pub g_back: f64,
    pub b_back: f64,
    pub distance: f64,
    pub fovy: f64,
    pub near: f64,
    pub far: f64,
    pub perspective: bool,
    pub lat: f64,
    pub lon: f64,
    pub minlat: f64,
    pub maxlat: f64,
    pub totalx: f64,
    pub totaly: f64,
    pub y0: f64,
    pub original_zoom: f64,
    pub modelview: Mat4,
}

impl Default for NavState {
    fn default() -> Self {
        Self {
            xmouse: 0.0,
            ymouse: 0.0,
            xcenter: 0.0,
            ycenter: 0.0,
            zcenter: 0.0,
            r_back: 1.0,
            g_back: 0.0,
            b_back: 1.0,
            distance: 10.0,
            fovy: 30.0,
            near: 0.1,
            far: 1000.0,
            perspective: false,
            lat: 0.0,
            lon: 0.0,
            minlat: -90.0,
            maxlat: 90.0,
            totalx: 0.0,
            totaly: 0.0,
            y0: 0.0,
            original_zoom: 10.0,
            modelview: crate::mat::identity(),
        }
    }
}

impl NavState {
    pub fn to_abi(&self) -> [f64; STATE_LEN] {
        let mut a = [0.0; STATE_LEN];
        a[IDX_XMOUSE] = self.xmouse;
        a[IDX_YMOUSE] = self.ymouse;
        a[IDX_XCENTER] = self.xcenter;
        a[IDX_YCENTER] = self.ycenter;
        a[IDX_ZCENTER] = self.zcenter;
        a[IDX_R_BACK] = self.r_back;
        a[IDX_G_BACK] = self.g_back;
        a[IDX_B_BACK] = self.b_back;
        a[IDX_DISTANCE] = self.distance;
        a[IDX_FOVY] = self.fovy;
        a[IDX_NEAR] = self.near;
        a[IDX_FAR] = self.far;
        a[IDX_PERSPECTIVE] = if self.perspective { 1.0 } else { 0.0 };
        a[IDX_LAT] = self.lat;
        a[IDX_LON] = self.lon;
        a[IDX_MINLAT] = self.minlat;
        a[IDX_MAXLAT] = self.maxlat;
        a[IDX_TOTALX] = self.totalx;
        a[IDX_TOTALY] = self.totaly;
        a[IDX_Y0] = self.y0;
        a[IDX_ORIGINAL_ZOOM] = self.original_zoom;
        a[IDX_MODELVIEW..IDX_MODELVIEW + 16].copy_from_slice(&self.modelview);
        a
    }

    pub fn from_abi(a: &[f64; STATE_LEN]) -> Self {
        let mut s = Self::default();
        s.xmouse = a[IDX_XMOUSE];
        s.ymouse = a[IDX_YMOUSE];
        s.xcenter = a[IDX_XCENTER];
        s.ycenter = a[IDX_YCENTER];
        s.zcenter = a[IDX_ZCENTER];
        s.r_back = a[IDX_R_BACK];
        s.g_back = a[IDX_G_BACK];
        s.b_back = a[IDX_B_BACK];
        s.distance = a[IDX_DISTANCE];
        s.fovy = a[IDX_FOVY];
        s.near = a[IDX_NEAR];
        s.far = a[IDX_FAR];
        s.perspective = a[IDX_PERSPECTIVE] != 0.0;
        s.lat = a[IDX_LAT];
        s.lon = a[IDX_LON];
        s.minlat = a[IDX_MINLAT];
        s.maxlat = a[IDX_MAXLAT];
        s.totalx = a[IDX_TOTALX];
        s.totaly = a[IDX_TOTALY];
        s.y0 = a[IDX_Y0];
        s.original_zoom = a[IDX_ORIGINAL_ZOOM];
        s.modelview.copy_from_slice(&a[IDX_MODELVIEW..IDX_MODELVIEW + 16]);
        s
    }

    pub fn record_mouse(&mut self, x: f64, y: f64) {
        self.xmouse = x;
        self.ymouse = y;
    }

    pub fn start_rotate(&mut self, x: f64, y: f64) {
        self.record_mouse(x, y);
    }

    pub fn get_viewangle(&self) -> (f64, f64) {
        (self.lat, self.lon)
    }

    pub fn get_zoom_distance(&self) -> f64 {
        self.distance
    }

    pub fn set_zoom_distance(&mut self, distance: f64) {
        self.distance = distance;
    }

    pub fn set_eyepoint(&mut self, distance: f64) {
        self.distance = distance;
    }

    pub fn start_zoom(&mut self, y: f64) {
        self.y0 = y;
        self.original_zoom = self.distance;
    }

    pub fn set_latitudelimits(&mut self, minlat: f64, maxlat: f64) -> bool {
        if maxlat > 180.0 || minlat < -180.0 || maxlat <= minlat {
            return false;
        }
        self.maxlat = maxlat;
        self.minlat = minlat;
        true
    }

    pub fn set_background(&mut self, r: f64, g: f64, b: f64) {
        self.r_back = r;
        self.g_back = g;
        self.b_back = b;
    }

    pub fn set_centerpoint(&mut self, x: f64, y: f64, z: f64) {
        self.xcenter = x;
        self.ycenter = y;
        self.zcenter = z;
    }

    /// Exact port of `glnav.py`'s `snap()`.
    pub fn snap(a: f64) -> f64 {
        let m = a - (a / 90.0).floor() * 90.0;
        if m < 3.0 {
            a - m
        } else if m > 87.0 {
            a - m + 90.0
        } else {
            a
        }
    }

    /// Exact port of `glnav.glRotateScene` angle computation.
    pub fn rotate_angles(&mut self, x: f64, y: f64, mousex: f64, mousey: f64) -> (f64, f64) {
        let lat = self.maxlat.min(self.minlat.max(self.lat + (y - mousey) * 0.5));
        let raw_lon = self.lon + (x - mousex) * 0.5;
        let lon = raw_lon - (raw_lon / 360.0).floor() * 360.0;
        self.lat = lat;
        self.lon = lon;
        (Self::snap(lat), Self::snap(lon))
    }
}

/// Port of `MyOpengl.select_prime` / `select_cancel` / `select_fire` (axis.py).
#[derive(Clone, Copy, Debug, Default)]
pub struct SelectPrime {
    pub primed: Option<(i32, i32)>,
}

impl SelectPrime {
    pub fn prime(&mut self, x: i32, y: i32) {
        self.primed = Some((x, y));
    }

    pub fn cancel(&mut self, x: i32, y: i32) {
        if let Some((px, py)) = self.primed {
            if x != px || y != py {
                self.primed = None;
            }
        }
    }

    pub fn fire(&self) -> bool {
        self.primed.is_some()
    }
}

pub fn v3distsq(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    d.0 * d.0 + d.1 * d.1 + d.2 * d.2
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snap_matches_python_modulo() {
        assert_eq!(NavState::snap(88.5), 90.0);
        assert_eq!(NavState::snap(2.0), 0.0);
        assert_eq!(NavState::snap(45.0), 45.0);
        assert_eq!(NavState::snap(-1.0), 0.0);
    }

    #[test]
    fn select_prime_state() {
        let mut s = SelectPrime::default();
        assert!(!s.fire());
        s.prime(10, 20);
        assert!(s.fire());
        s.cancel(10, 20);
        assert!(s.fire());
        s.cancel(11, 20);
        assert!(!s.fire());
    }
}
