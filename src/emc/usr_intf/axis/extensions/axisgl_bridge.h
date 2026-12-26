/* Bridge from the Togl C extension to the Rust `libaxisgl.so` GLX kernel. */
#ifndef AXISGL_BRIDGE_H
#define AXISGL_BRIDGE_H

#include <X11/Xlib.h>
#include <X11/Xutil.h>

typedef struct {
    int rgba_flag;
    int rgba_red, rgba_green, rgba_blue;
    int alpha_flag, alpha_size;
    int depth_flag, depth_size;
    int double_flag;
    int stencil_flag, stencil_size;
    int accum_flag, accum_red, accum_green, accum_blue, accum_alpha;
    int aux_number;
    int indirect;
    int private_cmap_flag;
    void *share_list;
} AxisGlxConfig;

typedef struct {
    Display *(*tk_display)(void *);
    int (*tk_screen_number)(void *);
    unsigned long (*tk_window_id)(void *);
    int (*tk_width)(void *);
    int (*tk_height)(void *);
    Visual *(*tk_visual)(void *);
    Colormap (*tk_colormap)(void *);
    void (*tk_set_window_visual)(void *, Visual *, int, Colormap);
} AxisGlTkFns;

typedef struct {
    unsigned long window;
    void *context;
    unsigned long colormap;
    Visual *visual;
    int visual_depth;
    char error[128];
} AxisGlxResult;

typedef int (*axisgl_create_x11_fn)(void *, unsigned long, int, int,
                                    const AxisGlxConfig *, const AxisGlTkFns *,
                                    AxisGlxResult *);
typedef int (*axisgl_make_current_fn)(void *, unsigned long, void *, const AxisGlTkFns *);
typedef void (*axisgl_swap_buffers_fn)(void *, unsigned long, const AxisGlTkFns *);
typedef void (*axisgl_resize_fn)(void *, unsigned long, int, int, const AxisGlTkFns *);
typedef void (*axisgl_destroy_fn)(void *, unsigned long, void *, unsigned long,
                                  const AxisGlTkFns *);

extern axisgl_create_x11_fn axisgl_p_create_x11;
extern axisgl_make_current_fn axisgl_p_make_current;
extern axisgl_swap_buffers_fn axisgl_p_swap_buffers;
extern axisgl_resize_fn axisgl_p_resize;
extern axisgl_destroy_fn axisgl_p_destroy;
extern AxisGlTkFns axisgl_tk_fns;

#endif
