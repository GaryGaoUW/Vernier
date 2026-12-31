#!/usr/bin/env python3
"""Print the RTL source list from info.yaml (`project.source_files`).

Used by test/Makefile and scripts/*.sh so the source list lives in exactly one
place. Output: one path per line, or space-separated with --oneline.
Paths are relative to src/ unless --abs is given.

Only the standard library is required (CI's test job installs just cocotb and
pytest). If PyYAML is available it is used; otherwise a small parser handles the
block-list form used by the Tiny Tapeout template:

    project:
      source_files:
        - "project.v"

Exits non-zero (and prints nothing on stdout) if the list is missing or empty,
so a broken info.yaml fails the build instead of silently compiling nothing.
"""

import argparse
import os
import re
import sys


def _parse_minimal(text):
    files = []
    in_project = False
    in_list = False
    list_indent = None
    for line in text.splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        indent = len(line) - len(line.lstrip())
        if indent == 0:
            in_project = re.match(r"project\s*:", stripped) is not None
            in_list = False
            continue
        if not in_project:
            continue
        if re.match(r"source_files\s*:\s*(#.*)?$", stripped):
            in_list = True
            list_indent = indent
            continue
        if in_list:
            m = re.match(r"-\s*(.*)$", stripped)
            if m and indent >= list_indent:
                item = m.group(1).strip()
                # strip trailing comment after a quoted value
                q = re.match(r"""^(["'])(.*?)\1""", item)
                if q:
                    item = q.group(2)
                else:
                    item = item.split("#", 1)[0].strip()
                if item:
                    files.append(item)
                continue
            in_list = False
    return files


def read_sources(info_yaml):
    with open(info_yaml, encoding="utf-8") as f:
        text = f.read()
    try:
        import yaml  # type: ignore
    except ImportError:
        return _parse_minimal(text)
    data = yaml.safe_load(text) or {}
    files = (data.get("project") or {}).get("source_files") or []
    return [str(x) for x in files]


def main():
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--info", default=os.path.join(root, "info.yaml"))
    ap.add_argument("--abs", action="store_true", help="print absolute paths under src/")
    ap.add_argument("--oneline", action="store_true", help="space-separated output")
    args = ap.parse_args()

    files = read_sources(args.info)
    if not files:
        print(f"error: no project.source_files in {args.info}", file=sys.stderr)
        return 1
    src_dir = os.path.join(os.path.dirname(os.path.abspath(args.info)), "src")
    if args.abs:
        files = [os.path.join(src_dir, f) for f in files]
    missing = [f for f in files if not os.path.isfile(os.path.join(src_dir, f) if not args.abs else f)]
    if missing:
        print(f"error: source file(s) listed in info.yaml not found: {missing}", file=sys.stderr)
        return 1
    print((" " if args.oneline else "\n").join(files))
    return 0


if __name__ == "__main__":
    sys.exit(main())
