#!/usr/bin/env python3
"""Migrate a backed-up MoonLight state document to child motor programs.

Run before flashing the new firmware. Never rewrites the input or uploads files.
The output has the same document shape as the input (per-root or full export).
"""
import argparse
import copy
import json
from pathlib import Path

FIELDS = {
    "CrazyProgram": ("Crazy", ("crazySpeedPercent", "crazyMinDegrees", "crazyMaxDegrees",
                              "crazyPauseMs", "crazyDurationSec")),
    "GravityProgram": ("Gravity", ("gravityScript", "gravityCenterDeg", "gravityDamping",
                                  "gravityHourMs", "gravityMinuteMs")),
}


def nodes(document):
    for key, value in document.items():
        if isinstance(value, dict):
            yield key, value
            yield from nodes(value)


def migrate(document, other_names=()):
    """Return a new document and an audit list. Never modify the caller's object."""
    if not isinstance(document, dict) or not any(isinstance(v, dict) for v in document.values()):
        raise ValueError("Expected a nested MoonLight state document, not a legacy flat file")
    result = copy.deepcopy(document)
    used = {name for name, _ in nodes(result)} | set(other_names)
    changes = []
    for name, tower in list(nodes(result)):
        if tower.get("type") != "Watchtower":
            continue
        for kind, (base, keys) in FIELDS.items():
            values = {key: tower[key] for key in keys if key in tower}
            if not values:
                continue
            # A partially migrated document may contain valuable new settings. Refuse
            # to choose between versions rather than silently overwrite either one.
            if any(isinstance(v, dict) and v.get("type") == kind for v in tower.values()):
                raise ValueError(f"{name}: both old settings and a {kind} child exist; resolve manually")
            for i in range(1, 10000):
                candidate = base if i == 1 else f"{base}-{i}"
                if candidate not in used and len(candidate.encode()) < 16:
                    break
            else:
                raise ValueError(f"{name}: no free child name for {kind}")
            used.add(candidate)
            tower[candidate] = {"type": kind, "$patch": "replace", "enabled": True, **values}
            for key in values:
                del tower[key]
            changes.append(f"{name}/{candidate}: moved {', '.join(values)}")
    return result, changes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="backed-up Kinematics.json or full nested state export")
    parser.add_argument("output", type=Path, help="new output file (must not exist)")
    parser.add_argument("--config-dir", type=Path, help="directory of other backed-up root JSON files for name collision checks; defaults to source directory")
    args = parser.parse_args()
    try:
        if args.output.exists() or args.source.resolve() == args.output.resolve():
            raise ValueError("Choose a new output file; the backup is never overwritten")
        document = json.loads(args.source.read_text(encoding="utf-8"))
        used = set()
        for path in (args.config_dir or args.source.parent).glob("*.json"):
            if path.resolve() == args.source.resolve():
                continue
            other = json.loads(path.read_text(encoding="utf-8"))
            if isinstance(other, dict):
                used.update(name for name, _ in nodes(other))
        result, changes = migrate(document, used)
        with args.output.open("x", encoding="utf-8") as out:
            json.dump(result, out, ensure_ascii=False, indent=2)
            out.write("\n")
        for change in changes:
            print(change)
        print(f"{len(changes)} program(s) migrated to {args.output}; original unchanged")
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
