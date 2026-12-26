#!/usr/bin/env python3
"""Python business-callback bridge for the Rust GTK3 entry point (`gmoccapy-rs`).

Rust owns gtk::init(), the Glade Builder widget tree, signal connections and
gtk::main(). Every declared Glade signal is dispatched here by handler name.
"""
import traceback

_HANDLERS = {}


def register(handler_name, callback):
    _HANDLERS[handler_name] = callback


def register_app(app):
    """Bind all `on_*` methods of a GMOCCAPY app instance by name."""
    for name in dir(app):
        if name.startswith("on_") or name.startswith("_on_"):
            attr = getattr(app, name)
            if callable(attr):
                register(name, attr)


def dispatch(handler, widget_id, signal_name):
    callback = _HANDLERS.get(handler)
    if callback is None:
        return None
    try:
        # GTK signal handlers in gmoccapy.py have signatures (widget, ...).
        # Rust passes the widget id; the app can resolve it via its Widgets holder.
        return callback(widget_id, signal_name)
    except Exception:
        traceback.print_exc()
        return None
