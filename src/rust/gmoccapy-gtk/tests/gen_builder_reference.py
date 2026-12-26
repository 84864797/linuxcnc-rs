#!/usr/bin/env python3
"""Generate golden Gtk.Builder object/signal report from PyGObject."""
import json
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
sys.path[:0] = [os.path.join(ROOT, "lib/python"), os.path.join(ROOT, "src/emc/usr_intf")]
os.environ["HOME"] = os.path.join(ROOT, "src/target/gtk-probe")
os.environ.setdefault("CONFIG_DIR", ROOT)
os.environ.setdefault("LINUXCNC_TCL_DIR", ROOT)
os.environ.setdefault("INI_FILE_NAME", os.path.join(ROOT, "configs/sim/gmoccapy/gmoccapy.ini"))

import gi
gi.require_version("Gtk", "3.0")
from gi.repository import Gtk
import gladevcp.hal_pythonplugin
import gmoccapy

GLADE = os.path.join(ROOT, "src/emc/usr_intf/gmoccapy/gmoccapy.glade")
builder = Gtk.Builder()
builder.add_from_file(GLADE)

objects = []
signals = []
current_id = None
for m in re.finditer(r"<(/?)(object|signal)([^>]*)>", open(GLADE).read()):
    closing, tag, attrs = m.group(1), m.group(2), m.group(3)
    def attr(name):
        a = re.search(name + r'\s*=\s*"([^"]*)"', attrs)
        return a.group(1) if a else None
    if tag == "object":
        if closing:
            current_id = None
        else:
            oid = attr("id")
            if oid:
                assert builder.get_object(oid) is not None, oid
                objects.append([oid, attr("class") or ""])
                current_id = oid
    elif tag == "signal" and not closing and current_id:
        signals.append([current_id, attr("name"), attr("handler")])

out = os.path.join(os.path.dirname(__file__), "reference_builder.json")
with open(out, "w") as f:
    json.dump({"objects": objects, "signals": signals}, f, indent=1, sort_keys=True)
print("wrote", out, "objects:", len(objects), "signals:", len(signals))
