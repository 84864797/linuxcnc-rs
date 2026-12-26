//! Exact port of `glnav.GlNavBase` high-level mouse/view methods.
//! Tk callbacks are supplied through [`ViewHost`] so this module stays pure Rust.

use crate::gl::{self, Arg, GlSink};
use crate::nav::{v3distsq, NavState};

pub trait ViewHost {
    fn winfo_width(&self) -> i32;
    fn winfo_height(&self) -> i32;
    fn extents_info(&self) -> ([f64; 3], [f64; 3]);
    fn is_lathe(&self) -> bool;
    fn activate(&mut self);
    fn redraw(&mut self);
    fn project(&self, obj_c: [f64; 3]) -> [f64; 3];
    fn unproject(&self, p: [f64; 3]) -> [f64; 3];
}

pub fn set_eyepoint_from_extents<S: GlSink, H: ViewHost>(
    sink: &mut S,
    w: &mut NavState,
    host: &mut H,
    e1: f64,
    e2: f64,
) {
    let width = host.winfo_width() as f64;
    let height = host.winfo_height() as f64;
    let ztran = 2.0_f64.max(e1).max(e2 * width / height).powi(2);
    w.set_eyepoint(ztran - w.zcenter);
    w_redraw(sink, w, host);
}

fn w_redraw<S: GlSink, H: ViewHost>(_sink: &mut S, _w: &mut NavState, host: &mut H) {
    host.redraw();
}

pub fn scale<S: GlSink, H: ViewHost>(
    sink: &mut S,
    w: &mut NavState,
    host: &mut H,
    x: f64,
    y: f64,
    event_y: f64,
) {
    let mut scale = 1.0 - 0.01 * (event_y - w.ymouse);
    if scale < 0.001 {
        scale = 0.001;
    } else if scale > 1000.0 {
        scale = 1000.0;
    }
    let newdistance = w.distance * scale;
    if newdistance < 1e-30 || newdistance > 1e30 {
        return;
    }
    w.distance = newdistance;
    w_redraw(sink, w, host);
    w.record_mouse(x, y);
}

pub fn rotate<S: GlSink, H: ViewHost>(
    sink: &mut S,
    w: &mut NavState,
    host: &mut H,
    x: f64,
    y: f64,
) {
    host.activate();
    w.perspective = true;
    gl::gl_rotate_scene(
        sink,
        w,
        0.5,
        w.xcenter,
        w.ycenter,
        w.zcenter,
        x,
        y,
        w.xmouse,
        w.ymouse,
    );
    w_redraw(sink, w, host);
    w.record_mouse(x, y);
}

pub fn translate<S: GlSink, H: ViewHost>(
    sink: &mut S,
    w: &mut NavState,
    host: &mut H,
    x: f64,
    y: f64,
) {
    host.activate();
    let win_height = host.winfo_height().max(1) as f64;
    let obj_c = [w.xcenter, w.ycenter, w.zcenter];
    let win = host.project(obj_c);
    let unproj_in = [win[0], win[1] + 0.5 * win_height, win[2]];
    sink.call("gluProject", vec![Arg::F(obj_c[0]), Arg::F(obj_c[1]), Arg::F(obj_c[2])]);
    sink.call("gluUnProject", vec![Arg::F(unproj_in[0]), Arg::F(unproj_in[1]), Arg::F(unproj_in[2])]);
    let obj = host.unproject(unproj_in);
    let dist = v3distsq(obj, obj_c).sqrt();
    let scale = (dist / (0.5 * win_height)).abs();
    gl::gl_translate_scene(sink, scale, x, y, w.xmouse, w.ymouse);
    w.totalx += x - w.xmouse;
    w.totaly -= w.ymouse - y;
    w_redraw(sink, w, host);
    w.record_mouse(x, y);
}

pub fn zoomin<S: GlSink, H: ViewHost>(sink: &mut S, w: &mut NavState, host: &mut H) {
    w.distance /= 1.1;
    w_redraw(sink, w, host);
}

pub fn zoomout<S: GlSink, H: ViewHost>(sink: &mut S, w: &mut NavState, host: &mut H) {
    w.distance *= 1.1;
    w_redraw(sink, w, host);
}

pub fn start_zoom(w: &mut NavState, y: f64) {
    w.start_zoom(y);
}

pub fn continue_zoom<S: GlSink, H: ViewHost>(sink: &mut S, w: &mut NavState, host: &mut H, y: f64) {
    let dy = y - w.y0;
    w.distance = w.original_zoom * (1.25_f64).powf(dy / 16.0);
    w_redraw(sink, w, host);
}

pub fn set_viewangle<S: GlSink, H: ViewHost>(
    sink: &mut S,
    w: &mut NavState,
    host: &mut H,
    lat: f64,
    lon: f64,
    forcerotate: bool,
) {
    w.lat = lat;
    w.lon = lon;
    if forcerotate || w.perspective {
        gl::gl_rotate_scene(
            sink,
            w,
            0.5,
            w.xcenter,
            w.ycenter,
            w.zcenter,
            0.0,
            0.0,
            0.0,
            0.0,
        );
    }
    w_redraw(sink, w, host);
}

pub fn set_zoom_distance<S: GlSink, H: ViewHost>(
    sink: &mut S,
    w: &mut NavState,
    host: &mut H,
    distance: f64,
) {
    w.set_zoom_distance(distance);
    w_redraw(sink, w, host);
}

pub fn set_background<S: GlSink, H: ViewHost>(
    sink: &mut S,
    w: &mut NavState,
    host: &mut H,
    r: f64,
    g: f64,
    b: f64,
) {
    w.set_background(r, g, b);
    w_redraw(sink, w, host);
}

pub fn set_centerpoint<S: GlSink, H: ViewHost>(
    sink: &mut S,
    w: &mut NavState,
    host: &mut H,
    x: f64,
    y: f64,
    z: f64,
) {
    w.set_centerpoint(x, y, z);
    w_redraw(sink, w, host);
}

pub fn reset<S: GlSink, H: ViewHost>(sink: &mut S, w: &mut NavState, host: &mut H) {
    sink.call("glMatrixMode", vec![Arg::F(gl::GL_MODELVIEW as f64)]);
    sink.call("glLoadIdentity", vec![]);
    w_redraw(sink, w, host);
    w.totalx = 0.0;
    w.totaly = 0.0;
}

fn set_view_common<S: GlSink, H: ViewHost>(
    sink: &mut S,
    w: &mut NavState,
    host: &mut H,
    mid: [f64; 3],
    e1: f64,
    e2: f64,
) {
    sink.call(
        "glTranslatef",
        vec![Arg::F(-mid[0]), Arg::F(-mid[1]), Arg::F(-mid[2])],
    );
    set_eyepoint_from_extents(sink, w, host, e1, e2);
    w.perspective = false;
}

pub fn set_view_x<S: GlSink, H: ViewHost>(sink: &mut S, w: &mut NavState, host: &mut H) {
    reset(sink, w, host);
    sink.call("glRotatef", vec![Arg::F(-90.0), Arg::F(0.0), Arg::F(1.0), Arg::F(0.0)]);
    sink.call("glRotatef", vec![Arg::F(-90.0), Arg::F(1.0), Arg::F(0.0), Arg::F(0.0)]);
    let (mid, size) = host.extents_info();
    set_view_common(sink, w, host, mid, size[1], size[2]);
    w.lat = -90.0;
    w.lon = 270.0;
    w_redraw(sink, w, host);
}

pub fn set_view_y<S: GlSink, H: ViewHost>(sink: &mut S, w: &mut NavState, host: &mut H) {
    reset(sink, w, host);
    sink.call("glRotatef", vec![Arg::F(-90.0), Arg::F(1.0), Arg::F(0.0), Arg::F(0.0)]);
    if host.is_lathe() {
        sink.call("glRotatef", vec![Arg::F(90.0), Arg::F(0.0), Arg::F(1.0), Arg::F(0.0)]);
    }
    let (mid, size) = host.extents_info();
    set_view_common(sink, w, host, mid, size[0], size[2]);
    w.lat = -90.0;
    w.lon = 0.0;
    w_redraw(sink, w, host);
}

pub fn set_view_y2<S: GlSink, H: ViewHost>(sink: &mut S, w: &mut NavState, host: &mut H) {
    reset(sink, w, host);
    sink.call("glRotatef", vec![Arg::F(90.0), Arg::F(1.0), Arg::F(0.0), Arg::F(0.0)]);
    sink.call("glRotatef", vec![Arg::F(90.0), Arg::F(0.0), Arg::F(1.0), Arg::F(0.0)]);
    let (mid, size) = host.extents_info();
    set_view_common(sink, w, host, mid, size[0], size[2]);
    w.lat = -90.0;
    w.lon = 0.0;
    w_redraw(sink, w, host);
}

pub fn set_view_z<S: GlSink, H: ViewHost>(sink: &mut S, w: &mut NavState, host: &mut H) {
    reset(sink, w, host);
    let (mid, size) = host.extents_info();
    set_view_common(sink, w, host, mid, size[0], size[1]);
    w.lat = 0.0;
    w.lon = 0.0;
    w_redraw(sink, w, host);
}

pub fn set_view_z2<S: GlSink, H: ViewHost>(sink: &mut S, w: &mut NavState, host: &mut H) {
    reset(sink, w, host);
    sink.call("glRotatef", vec![Arg::F(-90.0), Arg::F(0.0), Arg::F(0.0), Arg::F(1.0)]);
    let (mid, size) = host.extents_info();
    set_view_common(sink, w, host, mid, size[1], size[0]);
    w.lat = 0.0;
    w.lon = 270.0;
    w_redraw(sink, w, host);
}

pub fn set_view_p<S: GlSink, H: ViewHost>(sink: &mut S, w: &mut NavState, host: &mut H) {
    reset(sink, w, host);
    w.perspective = true;
    let (mid, size) = host.extents_info();
    sink.call(
        "glTranslatef",
        vec![Arg::F(-mid[0]), Arg::F(-mid[1]), Arg::F(-mid[2])],
    );
    let mut diagonal = (size[0] * size[0] + size[1] * size[1] + size[2] * size[2]).sqrt();
    if diagonal > 1e99 {
        diagonal = 5.0;
    }
    let width = host.winfo_width() as f64;
    let height = host.winfo_height() as f64;
    let fovx = if height == 0.0 { w.fovy } else { w.fovy * width / height };
    let fov = fovx.min(w.fovy);
    w.set_eyepoint(
        (diagonal * 1.1 + 1.0) / 2.0 / (fov * std::f64::consts::PI / 180.0 / 2.0).sin(),
    );
    w.lat = -60.0;
    w.lon = 335.0;
    gl::gl_rotate_scene(
        sink,
        w,
        1.0,
        mid[0],
        mid[1],
        mid[2],
        0.0,
        0.0,
        0.0,
        0.0,
    );
    w_redraw(sink, w, host);
}
