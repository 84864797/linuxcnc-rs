# Touchy is Copyright (c) 2009  Chris Radek <chris@timeguy.com>
#
# Touchy is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 2 of the License, or
# (at your option) any later version.
#
# Touchy is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.



import os, configparser
try:
    import gmoccapy_rust
except ImportError:
    gmoccapy_rust = None

cp = configparser.RawConfigParser
class preferences(cp):
    types = {
        bool: cp.getboolean,
        float: cp.getfloat,
        int: cp.getint,
        str: cp.get,
        repr: lambda self, section, option: eval(cp.get(self, section, option)),
    }

    def __init__(self, path = None):
        self._rust = gmoccapy_rust if gmoccapy_rust and gmoccapy_rust.available() else None
        cp.__init__(self)
        if not path:
            path = "~/.gmoccapy_preferences"
        self.fn = os.path.expanduser(path)
        self.read(self.fn)

    def getpref(self, option, default = False, type = bool):
        m = self.types.get(type)
        try:
            if self._rust and type in (bool, float, int, str):
                raw = cp.get(self, "DEFAULT", option)
                if isinstance(raw, str):
                    value = self._rust.convert_pref(raw, type)
                    if value is not None:
                        return value
            o = m(self, "DEFAULT", option)
        except Exception as detail:
            print(detail)
            self.set("DEFAULT", option, default)
            with open(self.fn, "w") as stream:
                self.write(stream)
            if type in(bool, float, int):
                o = type(default)
            else:
                o = default
        return o

    def putpref(self, option, value, type = str):
        self.set("DEFAULT", option, type(value))
        with open(self.fn, "w") as stream:
            self.write(stream)
