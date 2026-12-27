#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""The messages between the AMS and the ECU, and from both for a logger: from can/messages.toml to the DBC, the list
and the C code. The same file in DER26-AMS and DER26-ECU.

  can_messages.py          write can/ams_ecu.dbc, can/MESSAGES.md and <board>/shared/can/ams_ecu_messages.h
  can_messages.py check    fail if one of them is not up to date
"""
import json
import sys
import tomllib
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BOARDS = [board for board in ("AMS", "ECU") if (ROOT / board).is_dir()]
BITS = {"bit": 1, "crc": 8} | {f"{s}{n}": n for s, n in (*(("u", n) for n in (2, 3, 4, 5, 6, 7, 8, 16, 24, 32)), ("i", 8), ("i", 16), ("i", 32))}


def load():
    messages = tomllib.loads((ROOT / "can/messages.toml").read_text(encoding="utf-8"))
    ids = set()
    for name, m in messages.items():
        m["fields"] = messages[m["same_fields_as"]]["fields"] if "same_fields_as" in m else m["fields"]
        used = {}       # page: bits, None for the fields on every page
        for field, f in m["fields"].items():
            byte, _, bit = f["at"].partition(".")
            f["byte"], f["bit"], f["type"] = int(byte), int(bit or 0), f.get("type", "bit")
            f["bits"] = BITS[f["type"]]
            whole = f["bits"] >= 16
            if f["byte"] + max(f["bits"] // 8, 1) > 8 or (whole and f["bit"]) or (not whole and f["bit"] + f["bits"] > 8):
                sys.exit(f"{name}.{field} does not fit at {f['at']}")
            mask = ((1 << f["bits"]) - 1) << (8 * f["byte"] + f["bit"])
            f["pages"] = [f["on"]] if isinstance(f.get("on"), int) else f.get("on", [])
            if f["pages"] and "page" not in m:
                sys.exit(f"{name}.{field} is on a page, but {name} has none")
            if any(used.get(p, 0) & mask for p in ([*f["pages"], None] if f["pages"] else [*used])):
                sys.exit(f"{name}.{field} is on top of another field")
            for p in f["pages"] or [None]:
                used[p] = used.get(p, 0) | mask
            if not m.get("id_only") and (f["pages"] or f["bits"] == 24):
                sys.exit(f"{name}.{field}: the C code cannot do that, only a message with id_only")
        if "page" in m and m["page"] not in m["fields"]:
            sys.exit(f"{name}: there is no field {m['page']}")
        if m["id"] in ids:
            sys.exit(f"{name}: 0x{m['id']:X} is used twice")
        ids.add(m["id"])
    return messages


def checksum():
    """Of the list without its comments. Two programs with the same number read the messages the same way."""
    listed = tomllib.loads((ROOT / "can/messages.toml").read_text(encoding="utf-8"))
    return zlib.crc32(json.dumps(listed, sort_keys=True).encode())


def text(f):
    return ", ".join(x for x in (
        f"{f.get('scale', 1):g} {f.get('unit', '')}".strip() if "scale" in f else f.get("unit", ""),
        f"offset {f['offset']}" if "offset" in f else "", f.get("note", "")) if x)


def pages(f):
    p = f["pages"]
    return f"{p[0]} to {p[-1]}" if len(p) > 2 and p == list(range(p[0], p[-1] + 1)) else ", ".join(map(str, p))


def c_header(messages):
    out = ["/* Written by Tools/can_messages.py from can/messages.toml. Do not change it here.",
           " * Author: Mahad Faisal* (2026)", " *",
           " * One struct for each message, with the raw numbers of the message. _pack writes the",
           " * eight bytes, unused bits are 0. _unpack reads them and checks nothing.",
           " * A message with only its id is for a log: its fields are in can/MESSAGES.md. */",
           "#ifndef AMS_ECU_MESSAGES_H", "#define AMS_ECU_MESSAGES_H", "", "#include <stdbool.h>", "#include <stdint.h>", "",
           "/* The same number: the other board knows the same messages */", f"#define CAN_MESSAGES_HASH 0x{checksum():08X}u", "",
           "/* CRC-8 SAE J1850 over the id and bytes 0 to 6 */",
           "static inline uint8_t can_checksum(uint16_t id, const uint8_t d[8])", "{",
           "    uint8_t crc = 0xFFu;", "    for(int i = -2; i < 7; i++)", "    {",
           "        crc ^= (i == -2) ? (uint8_t)(id >> 8) : ((i == -1) ? (uint8_t)id : d[i]);",
           "        for(int bit = 0; bit < 8; bit++) crc = (uint8_t)((crc << 1) ^ (((crc & 0x80u) != 0u) ? 0x1Du : 0u));",
           "    }", "    return (uint8_t)(crc ^ 0xFFu);", "}"]
    for name, m in messages.items():
        kind = m.get("same_fields_as", name)
        out += ["", f"/* 0x{m['id']:X}, from the {m['from']}" + (f", every {m['every_ms']} ms" if "every_ms" in m else "")
                + (f": {m['note']}" if "note" in m else "") + " */", f"#define CAN_ID_{name.upper()} 0x{m['id']:X}u"]
        if m.get("id_only"):
            continue
        if kind != name:
            out += [f"typedef can_{kind}_t can_{name}_t;"]
        else:
            out += ["typedef struct", "{"]
            for field, f in m["fields"].items():
                if f["type"] == "crc":
                    continue
                c = "bool" if f["bits"] == 1 else ("int" if f["type"][0] == "i" else "uint") + f"{max(f['bits'], 8)}_t"
                note = text(f)
                out.append(f"    {c} {field};".ljust(38) + (f"/* {note} */" if note else ""))
            out += [f"}} can_{name}_t;"]
        pack, unpack = [[] for _ in range(8)], []
        for field, f in m["fields"].items():
            b, bit, n = f["byte"], f["bit"], f["bits"]
            if f["type"] == "crc":
                continue
            if n == 32:
                for i in range(4):
                    pack[b + i].append(f"(uint8_t)((uint32_t)m->{field} >> {24 - 8 * i})" if i < 3 else f"(uint8_t)m->{field}")
                joined = " | ".join(f"((uint32_t)d[{b + i}] << {24 - 8 * i})" for i in range(3)) + f" | d[{b + 3}]"
                unpack.append(f"m->{field} = " + (f"(int32_t)({joined});" if f["type"][0] == "i" else f"{joined};"))
            elif n == 16:
                pack[b].append(f"(uint8_t)((uint16_t)m->{field} >> 8)")
                pack[b + 1].append(f"(uint8_t)m->{field}")
                unpack.append(f"m->{field} = ({'int' if f['type'][0] == 'i' else 'uint'}16_t)(((uint16_t)d[{b}] << 8) | d[{b + 1}]);")
            elif n == 8:
                pack[b].append(f"(uint8_t)m->{field}")
                unpack.append(f"m->{field} = " + (f"(int8_t)d[{b}];" if f["type"][0] == "i" else f"d[{b}];"))
            else:
                mask = f"0x{(1 << n) - 1:X}u"
                shift = f" << {bit}" if bit else ""
                one = f"(m->{field} ? 0x{1 << bit:02X}u : 0u)" if n == 1 else f"((m->{field} & {mask}){shift})"
                pack[b].append(one)
                unpack.append(f"m->{field} = " + (f"(d[{b}] & 0x{1 << bit:02X}u) != 0u;" if n == 1 else
                              f"(d[{b}]{f' >> {bit}' if bit else ''}) & {mask};"))
        crc = any(f["type"] == "crc" for f in m["fields"].values())
        out += ["", f"static inline void can_{name}_pack(const can_{name}_t *m, uint8_t d[8])", "{"]
        for i, parts in enumerate(pack):
            if crc and i == 7:
                out.append(f"    d[7] = can_checksum(CAN_ID_{name.upper()}, d);")
            elif len(parts) == 1 and parts[0].startswith("(uint8_t)"):
                out.append(f"    d[{i}] = {parts[0]};")
            elif parts:
                out.append(f"    d[{i}] = (uint8_t)(" + (" |\n" + " " * 21).join(parts) + ");")
            else:
                out.append(f"    d[{i}] = 0u;")
        out += ["}", "", f"static inline void can_{name}_unpack(const uint8_t d[8], can_{name}_t *m)", "{"]
        out += [f"    {line}" for line in unpack] + ["}"]
    return "\n".join([line.rstrip() for line in out] + ["", "#endif", ""])


def dbc(messages):
    out = ['VERSION ""', "", "NS_ :", "", "BS_:", "", "BU_: AMS ECU LOGGER", ""]
    notes = []
    for name, m in messages.items():
        to = m.get("to", "ECU" if m["from"] == "AMS" else "AMS")
        out.append(f"BO_ {m['id']} {name}: 8 {m['from']}")
        if "note" in m:
            notes.append(f'CM_ BO_ {m["id"]} "{m["note"]}";')
        for field, f in m["fields"].items():
            signed = f["type"][0] == "i"
            n = f["bits"]
            start = 8 * f["byte"] + (7 if n >= 16 else f["bit"] + n - 1)
            low, high = (-(1 << (n - 1)), (1 << (n - 1)) - 1) if signed else (0, (1 << n) - 1)
            k, o = f.get("scale", 1), f.get("offset", 0)
            # A field on several pages is one signal for each page: field_page
            for page in f["pages"] or [None]:
                signal = f"{field}_{page}" if len(f["pages"]) > 1 else field
                mux = " M" if field == m.get("page") else "" if page is None else f" m{page}"
                out.append(f' SG_ {signal}{mux} : {start}|{n}@0{"-" if signed else "+"} ({k:g},{o:g}) [{low * k + o:g}|{high * k + o:g}] "{f.get("unit", "")}" {to}')
                if "note" in f:
                    notes.append(f'CM_ SG_ {m["id"]} {signal} "{f["note"]}";')
        out.append("")
    out += notes + ['BA_DEF_ BO_ "GenMsgCycleTime" INT 0 65535;', 'BA_DEF_DEF_ "GenMsgCycleTime" 0;']
    out += [f'BA_ "GenMsgCycleTime" BO_ {m["id"]} {m["every_ms"]};' for m in messages.values() if "every_ms" in m]
    return "\n".join(out + [""])


def listing(messages):
    out = ["# CAN messages between the AMS and the ECU, and from both for a logger", "",
           "Written by `Tools/can_messages.py` from `messages.toml`. Do not change it here. 11-bit ids, 8 bytes, high byte first. `3.4` is byte 3, bit 4.", ""]
    for name, m in messages.items():
        out += [f"## 0x{m['id']:X} {name}", "", f"From the {m['from']}" + (f", every {m['every_ms']} ms" if "every_ms" in m else "")
                + (f". Too old after {m['old_after_ms']} ms" if "old_after_ms" in m else "") + "."
                + (f" {m['note'][0].upper()}{m['note'][1:]}." if "note" in m else ""), "",
                f"| {'Page | ' if 'page' in m else ''}At | Field | Type | Unit and meaning |", "|---" * (5 if "page" in m else 4) + "|"]
        out += [f"| {pages(f) + ' | ' if 'page' in m else ''}{f['at']} | {field} | {f['type']} | {text(f)} |" for field, f in m["fields"].items()] + [""]
    return "\n".join(out)


def main():
    messages = load()
    old = 0
    for path, new in ((ROOT / "can/ams_ecu.dbc", dbc(messages)), (ROOT / "can/MESSAGES.md", listing(messages)),
                      *((ROOT / board / "shared/can/ams_ecu_messages.h", c_header(messages)) for board in BOARDS)):
        if sys.argv[1:] != ["check"]:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(new, encoding="utf-8", newline="\n")
        elif not path.exists() or path.read_text(encoding="utf-8") != new:
            print(f"{path.relative_to(ROOT)} is not up to date: run python3 Tools/can_messages.py")
            old = 1
    if not old:
        print(f"CAN messages: {len(messages)} messages, {sum(len(m['fields']) for m in messages.values())} fields")
    return old


sys.exit(main())
