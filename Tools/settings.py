#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""The settings file of each board in this repo: check it and write the C header.
The same file in DER26-AMS and DER26-ECU.

  settings.py                      check ranges and rules, write config/<board>_settings.h
  settings.py check                the same check, and fail if the header is not up to date
  settings.py list [word]          all settings, or those with this word, for every build
  settings.py pair [OTHER_REPO]    the rules between the two boards. With both in this repo, give nothing
"""
import re
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILDS = ("wheels_up", "wheels_up_test", "drive", "drive_test", "bench")
OWN = ("wheels_up", "drive", "bench")           # columns for one build
NUMBERS = ("value", "test", *OWN)
KEYS = {*NUMBERS, "unit", "range", "scale", "as", "c", "note", "override"}


def boards_in(repo):
    """Board to (settings, rules), for every board that has its folder in this repo."""
    found = {board: load(repo, board) for board in ("AMS", "ECU") if (repo / board).is_dir()}
    if not found:
        raise SystemExit(f"no AMS or ECU folder in {repo}")
    return found


def load(repo, board):
    groups = tomllib.loads((repo / board / "config/settings.toml").read_text(encoding="utf-8"))
    rules = groups.pop("rules")
    return {f"{g}.{n}": item for g, items in groups.items() for n, item in items.items()}, rules


def value(item, build):
    own = build.removesuffix("_test")
    return item[own] if own in item else item["test"] if build.endswith("_test") and "test" in item else item["value"]


def in_c(item, v):
    """The number as the C code gets it."""
    if isinstance(v, bool):
        return str(int(v))
    number = v * item.get("scale", 1)
    kind = item.get("as", "int")
    if kind == "float":
        return f"{float(f'{number:.12g}')}f"
    if abs(number - round(number)) > 1e-9:
        raise ValueError(f"{v} {item.get('unit', '')} gives {number:g}, the code needs a whole number")
    return f"{round(number)}{'u' if kind == 'unsigned' else ''}"


def holds(rule, find):
    text = re.sub(r"[a-z]\w*(?:\.\w+)+", lambda m: repr(find(m[0])), rule)
    if not re.fullmatch(r"[\d.\s<>=e+\-]+", text):
        raise SystemExit(f"cannot read the rule: {rule}")
    return eval(text), text


def check(settings, rules):
    bad = []
    names = [item.get("c") for item in settings.values()]
    for name, item in settings.items():
        if set(item) - KEYS:
            bad.append(f"{name}: unknown {', '.join(sorted(set(item) - KEYS))}")
        if names.count(item.get("c")) != 1:
            bad.append(f"{name}: the C name must be there once")
        for key in NUMBERS:
            if key not in item or isinstance(item[key], bool):
                continue
            if "range" not in item or "unit" not in item:
                bad.append(f"{name}: needs a unit and a range")
                break
            low, high = item["range"]
            if not low <= item[key] <= high:
                bad.append(f"{name}: {key} = {item[key]} is not within {low} to {high}")
            try:
                in_c(item, item[key])
            except ValueError as e:
                bad.append(f"{name}: {key} = {e}")
    for rule in rules["must_hold"]:
        for build in BUILDS:
            ok, text = holds(rule, lambda n: value(settings[n], build))
            if not ok:
                bad.append(f"rule broken in the {build} build: {rule}  ({text})")
    return bad


def header(settings, board):
    when = {"wheels_up": f"{board}_WHEELS_UP_60S", "drive": f"{board}_DRIVE_60S",
            "bench": f"!({board}_WHEELS_UP_60S || {board}_DRIVE_60S)", "test": f"{board}_TEST_RELAXED"}
    out = ["/* Written by Tools/settings.py from config/settings.toml. Change it there.",
           " * Author: Mahad Faisal* (2026)",
           f" * Included by {board.lower()}_config.h, after the switches of the build. */",
           f"#ifndef {board}_SETTINGS_H", f"#define {board}_SETTINGS_H",
           f"#ifndef {board}_TEST_RELAXED", '#error "Include the config header of the board instead"', "#endif"]
    group = None
    for name, item in settings.items():
        if name.split(".")[0] != group:
            group = name.split(".")[0]
            out += ["", f"/* {group} */"]
        c = item["c"]
        unit = f" {item['unit']}" if "unit" in item else ""
        values = {k: item[k] for k in (*OWN, "test") if k in item}
        shown = ", ".join([f"{item['value']}{unit}", *(f"{k} {v}{unit}" for k, v in values.items())]).replace("True", "yes").replace("False", "no")
        lines, word = [], "#if"
        for key, v in values.items():
            lines += [f"{word} {when[key]}", f"#define {c} {in_c(item, v)}"]
            word = "#elif"
        last = f"#define {c} {in_c(item, item['value'])}"
        lines += ["#else", last, "#endif"] if values else [last]
        first = 1 if values else 0
        lines[first] = f"{lines[first]:<60} /* {name}: {shown} */"
        out += [f"#ifndef {c}", *lines, "#endif"] if item.get("override") else lines
    return "\n".join([*out, "", "#endif", ""])


def main():
    boards = boards_in(ROOT)
    command = sys.argv[1] if len(sys.argv) > 1 else "write"
    if command == "list":
        word = sys.argv[2] if len(sys.argv) > 2 else ""
        for settings, _ in boards.values():
            for name, item in settings.items():
                if word in name + item["c"] + item.get("note", ""):
                    print(f"{name:36} " + "  ".join(f"{b} {value(item, b)}" for b in BUILDS) + f"  {item.get('unit', '')}  {item['c']}")
        return 0
    failed = [one_board(board, *boards[board], command) for board in boards]
    if command == "pair":
        if len(sys.argv) > 2:
            boards = boards_in(Path(sys.argv[2]).resolve()) | boards
        if len(boards) != 2:
            raise SystemExit("pair needs both boards: give the folder of the other repo")
        bad = pair(boards)
        print("\n".join([*bad, f"AMS and ECU together, {len(bad)} problems"]))
        failed.append(bool(bad))
    return int(any(failed))


def pair(boards):
    bad = []
    for rule in boards["ECU"][1]["with_other_board"]:
        for build in BUILDS[:4]:
            ok, text = holds(rule, lambda n: value(boards[n.split(".")[0].upper()][0][n.split(".", 1)[1]], build))
            if not ok:
                bad.append(f"rule broken in the {build} build: {rule}  ({text})")
    return bad


def one_board(board, settings, rules, command):
    bad = check(settings, rules)
    path = ROOT / board / f"config/{board.lower()}_settings.h"
    if not bad and command == "write":
        path.write_text(header(settings, board), encoding="utf-8")
    if not bad and command == "check" and path.read_text(encoding="utf-8") != header(settings, board):
        bad.append(f"{path.name} is not up to date: run python3 Tools/settings.py")
    print("\n".join([*bad, f"{len(settings)} settings of the {board}, {len(bad)} problems"]))
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
