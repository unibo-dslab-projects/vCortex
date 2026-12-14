#!/usr/bin/env python3
"""Fail when a backend layer includes something it must not know about."""

import pathlib
import re
import sys

# folder -> folders it may include
LAYERS = {
    "domain": {"domain"},
    "geometry": {"domain", "geometry"},
    "model": {"domain", "geometry", "model"},
    "protocol": {"domain", "protocol"},
    "connectors": {"domain", "model", "connectors"},
    "io": {"domain", "geometry", "model", "protocol", "connectors", "io"},
}
# library -> folders that may include it
LIBRARIES = {
    "asio": {"io"},
    "crow": {"io"},
    "nlohmann": {"protocol", "connectors", "io"},
    "pcl": {"model", "io"},
}
INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]([^">]+)[">]')


def find_violations(backend):
    """One "path:line: reason" string for each include that breaks the two tables above.

    A folder missing from LAYERS is a violation too, so a new one cannot skip the check.
    Files directly in src/ (main.cpp) wire everything together and are not checked.
    """
    violations = []
    for root in (backend / "include" / "vcortex", backend / "src"):
        for path in sorted(root.rglob("*.[ch]pp")):
            folders = path.relative_to(root).parts[:-1]
            if not folders:
                continue
            layer = folders[0]
            shown_path = path.relative_to(backend).as_posix()
            if layer not in LAYERS:
                violations.append(f"{shown_path}: folder {layer} is not in the layer table")
                continue
            for line_number, line in enumerate(path.read_text().splitlines(), 1):
                include = INCLUDE.match(line)
                if not include:
                    continue
                include_parts = include.group(1).split("/")
                where = f"{shown_path}:{line_number}:"
                if ".." in include_parts:
                    violations.append(f"{where} relative include hides the folder it uses")
                    continue
                if include_parts[0] == "vcortex" and include_parts[1] not in LAYERS[layer]:
                    violations.append(f"{where} {layer} must not use {include_parts[1]}")
                library = include_parts[0].split(".")[0]
                if library in LIBRARIES and layer not in LIBRARIES[library]:
                    violations.append(f"{where} {layer} must not use {library}")
    return violations


if __name__ == "__main__":
    found = find_violations(pathlib.Path(__file__).resolve().parent.parent / "backend")
    print("\n".join(found) or "layers are clean")
    sys.exit(1 if found else 0)
