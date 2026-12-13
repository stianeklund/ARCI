#!/usr/bin/env python3
"""Generate components/CatParser/include/CatSpecTable.h from the CAT spec JSON.

spec/ts590sg_cat_commands_v3.json is the single source of truth for CAT
commands. This tool turns it into a constexpr table (one CommandSpec per spec
key, with its params and set/read/answer forms) that CatSpec.h reads.

Usage:
    python3 tools/gen_cat_spec.py           write the header
    python3 tools/gen_cat_spec.py --check   exit 1 if the committed header is stale

Exit codes: 0 ok, 1 --check found a stale header, 2 the spec has something this
tool does not understand (the message names the command and field).

A param has either a fixed "width" or, for variable-width text, "min_width"
and "max_width". TYPE_RULES (map_param) says how each spec param type becomes a
ParamType. Anything else the generator does not understand fails loudly: fix
the JSON at the source; the generator applies no per-command corrections.
"""
import argparse
import difflib
import json
import os
import re
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SPEC_REL = "spec/ts590sg_cat_commands_v3.json"
HEADER_REL = "components/CatParser/include/CatSpecTable.h"

KINDS = ("set", "read", "answer")
KIND_ENUM = {"set": "FrameKind::Set", "read": "FrameKind::Read", "answer": "FrameKind::Answer"}
COMMAND_KEYS = {"command", "name", "availability", "supports", "notes", "formats", "params",
                "examples", "parsing_notes"}
PARAM_KEYS = {"id", "type", "width", "description", "enum", "min", "max", "unit", "const", "value",
              "optional", "padding", "min_width", "max_width", "notes"}
LITERALS = set("0123456789 ")
INT32_MAX = 2**31 - 1
MAX_PARAMS = 31  # layout bytes 1..31 are param references, see CatSpecTypes.h


class SpecError(Exception):
    pass


def fail(where, message):
    raise SpecError(f"{where}: {message}")


# --- param type mapping (TYPE_RULES) ------------------------------------------

def param_widths(where, p):
    """Return (width, min_width): 'width' for a fixed field, 'min_width'..'max_width' for a variable one."""
    if "width" in p:
        if "min_width" in p or "max_width" in p:
            fail(where, "give either width or min_width/max_width")
        width = min_width = p["width"]
    else:
        width, min_width = p.get("max_width"), p.get("min_width")
    if not isinstance(width, int) or not 1 <= width <= 255:
        fail(where, f"width must be an integer 1..255, got {width!r}")
    if not isinstance(min_width, int) or not 0 <= min_width <= width:
        fail(where, f"min_width {min_width!r} outside 0..{width}")
    return width, min_width


def map_param(where, p):
    """Return (ParamType, width, minWidth, min, max, values) for one spec param."""
    extra = set(p) - PARAM_KEYS
    if extra:
        fail(where, f"unknown param keys {sorted(extra)}")
    ptype = p["type"]
    width, min_width = param_widths(where, p)
    if min_width != width and ptype not in ("text", "string"):
        fail(where, f"variable width is only supported for text/string, not {ptype}")

    if ptype == "number":
        if "value" in p:  # number with a fixed value (SM P1 "always 0")
            return const(where, width, str(p["value"]))
        lo, hi = p.get("min"), p.get("max")
        if hi is None:  # no range in the spec (frequencies); min, if given, must be 0
            if lo not in (None, 0):
                fail(where, "number has min but no max")
            if "padding" in p:
                fail(where, "space padding needs a range")
            return ("Digits", width, width, 0, 0, "")
        if not (isinstance(lo, int) and isinstance(hi, int) and 0 <= lo <= hi):
            fail(where, f"bad number range {lo!r}..{hi!r}")
        if hi > INT32_MAX or hi >= 10 ** width or width > 9:
            fail(where, f"range {lo}..{hi} / width {width} does not fit a 9-digit int32 field")
        padding = p.get("padding")
        if padding not in (None, "space"):
            fail(where, f"unknown padding {padding!r}")
        return ("PaddedNumber" if padding == "space" else "Number", width, width, lo, hi, "")
    if ptype == "enum":
        values = p.get("enum")
        if values is None:  # "see MD"-style enums without values: any digit(s)
            return ("Digits", width, width, 0, 0, "")
        keys = sorted(values)  # deterministic, independent of JSON order
        if not keys or any(len(k) != width for k in keys):
            fail(where, f"enum values {keys} do not all have width {width}")
        return ("Enum", width, width, 0, 0, "".join(keys))
    if ptype == "const":
        return const(where, width, str(p.get("const", "")))
    if ptype == "character":  # TY P1 "K"
        return const(where, width, str(p.get("value", "")))
    if ptype == "spaces":  # IF P2: five literal spaces
        return const(where, width, " " * width)
    if ptype == "signed":  # IF P3: sign then digits
        if width < 2:
            fail(where, "signed needs a sign and at least one digit")
        return ("Signed", width, width, 0, 0, "")
    if ptype == "alias":  # IF P7: the low two digits of the P6P7 channel number
        return ("Digits", width, width, 0, 0, "")
    if ptype in ("text", "string"):
        return ("Text", width, min_width, 0, 0, "")
    fail(where, f"unknown param type '{ptype}'")


def const(where, width, value):
    if len(value) != width:
        fail(where, f"const {value!r} does not have width {width}")
    return ("Const", width, width, 0, 0, value)


# --- formats ------------------------------------------------------------------

def parse_format(where, fmt, prefix, ids):
    """Split a format into ('lit', char) / ('param', id, repeats) items (param section only).

    repeats is how often a Pn token was spelled (it must equal the width), or None
    for a [name] bracket token, which stands for the whole param.
    """
    if not isinstance(fmt, str) or not fmt.startswith(prefix) or not fmt.endswith(";"):
        fail(where, f"format {fmt!r} must be '{prefix}...;'")
    body = fmt[len(prefix):-1]
    by_length = sorted(ids, key=len, reverse=True)  # P10 before P1
    items = []
    i = 0
    while i < len(body):
        if body[i] == "[":
            end = body.find("]", i)
            pid = body[i + 1:end] if end > 0 else None
            if pid not in ids or any(it[0] == "param" and it[1] == pid for it in items):
                fail(where, f"bracket token {body[i:end + 1]!r} in {fmt!r} is not a new param id")
            items.append(("param", pid, None))  # a bracket token spans the whole param
            i = end + 1
            continue
        elif body[i] == "P":
            token = next((pid for pid in by_length if body.startswith(pid, i)), None)
            if token is None:
                fail(where, f"unknown param reference at {body[i:]!r} in {fmt!r}")
            i += len(token)
        elif body[i] in LITERALS:
            items.append(("lit", body[i]))
            i += 1
            continue
        else:
            fail(where, f"unexpected character {body[i]!r} in {fmt!r}")
        if items and items[-1][0] == "param" and items[-1][1] == token:
            items[-1] = ("param", token, items[-1][2] + 1)
        else:
            if any(it[0] == "param" and it[1] == token for it in items):
                fail(where, f"param {token} is split in {fmt!r}")
            items.append(("param", token, 1))
    return items


def build_command(key, cmd):
    extra = set(cmd) - COMMAND_KEYS
    if extra:
        fail(key, f"unknown command keys {sorted(extra)}")
    if cmd.get("command") != key:
        fail(key, f"'command' {cmd.get('command')!r} differs from its key")
    if not re.fullmatch(r"[A-Z]{2}[0-9]?", key):
        fail(key, "key must be two capitals plus an optional selector digit")

    supports = cmd["supports"]
    if any(k not in KINDS for k in supports) or len(set(supports)) != len(supports):
        fail(key, f"bad supports {supports}")
    formats = cmd["formats"]
    if set(formats) != set(supports):
        fail(key, f"formats {sorted(formats)} do not match supports {sorted(supports)}")

    raw_params = cmd.get("params", [])
    ids = [p["id"] for p in raw_params]
    if len(set(ids)) != len(ids):
        fail(key, f"duplicate param ids {ids}")

    prefix = key[:2]
    forms = []  # (kind, items, original format text)
    for kind in KINDS:
        if kind not in formats:
            continue
        texts = formats[kind] if isinstance(formats[kind], list) else [formats[kind]]
        if isinstance(formats[kind], list) and kind != "set":
            fail(key, f"only set may list several formats, {kind} does")
        for text in texts:
            items = parse_format(f"{key}.{kind}", text, prefix, ids)
            if len(key) == 3 and (not items or items[0] != ("lit", key[2])):
                fail(key, f"{kind} format {text!r} must start with selector '{key[2]}'")
            forms.append((kind, items, text))

    referenced = {it[1] for _, items, _ in forms for it in items if it[0] == "param"}
    unreferenced = [pid for pid in ids if pid not in referenced]
    if unreferenced:
        fail(key, f"params {unreferenced} are not used by any format; fix the formats or params in the JSON")
    if len(raw_params) > MAX_PARAMS:
        fail(key, f"more than {MAX_PARAMS} params")

    params = []
    for p in raw_params:
        params.append((p["id"],) + map_param(f"{key}.{p['id']}", p))
    index = {pid: n for n, pid in enumerate(ids)}

    for kind, items, text in forms:
        for n, it in enumerate(items):
            if it[0] != "param":
                continue
            _, ptype, width, min_width, _, _, _ = params[index[it[1]]]
            if it[2] is not None and it[2] != width:
                fail(key, f"{it[1]} appears {it[2]}x in {text!r} but has width {width}")
            if min_width != width and n != len(items) - 1:
                fail(key, f"variable-width {it[1]} must be last in {text!r}")

    return {
        "key": key,
        "params": params,
        "forms": [(kind, layout(items, index), text) for kind, items, text in forms],
        "fixed_read": fixed_read(key, forms, params, index),
    }


def layout(items, index):
    out = []
    for it in items:
        out.append(it[1] if it[0] == "lit" else ("ref", index[it[1]] + 1))
    return out


def fixed_read(key, forms, params, index):
    """The complete read frame when it needs no caller-supplied value (AG -> 'AG0;')."""
    reads = [items for kind, items, _ in forms if kind == "read"]
    if len(reads) != 1:
        return ""
    text = key[:2]
    for it in reads[0]:
        if it[0] == "lit":
            text += it[1]
            continue
        _, ptype, width, _, lo, hi, values = params[index[it[1]]]
        if ptype == "Const":
            text += values
        elif ptype == "Number" and lo == hi:
            text += str(lo).zfill(width)
        else:
            return ""
    return text + ";"


# --- emit ---------------------------------------------------------------------

def cpp_string(text):
    out = ['"']
    for ch in text:
        if isinstance(ch, tuple):
            out.append("\\%03o" % ch[1])
        elif ch in '"\\':
            out.append("\\" + ch)
        elif " " <= ch <= "~":
            out.append(ch)
        else:
            raise SpecError(f"cannot emit character {ch!r}")
    out.append('"')
    return "".join(out)


def emit(commands, spec_rel):
    lines = [
        "// GENERATED by tools/gen_cat_spec.py from " + spec_rel + " -- do not edit.",
        "// Regenerate: python3 tools/gen_cat_spec.py   Verify: python3 tools/gen_cat_spec.py --check",
        "// Types and the layout encoding are documented in CatSpecTypes.h.",
        "#pragma once",
        "",
        "#include <array>",
        "",
        '#include "CatSpecTypes.h"',
        "",
        "namespace radio::cat::spec {",
        "namespace table {",
        "",
    ]
    for c in commands:
        name = c["key"]
        lines.append(f"// {name}")
        if c["params"]:
            lines.append(f"inline constexpr std::array<ParamSpec, {len(c['params'])}> {name}_PARAMS{{{{")
            for pid, ptype, width, min_width, lo, hi, values in c["params"]:
                lines.append(f"    {{{cpp_string(pid)}, ParamType::{ptype}, {width}, {min_width}, {lo}, {hi}, "
                             f"{cpp_string(values)}}},")
            lines.append("}};")
        if c["forms"]:
            lines.append(f"inline constexpr std::array<Form, {len(c['forms'])}> {name}_FORMS{{{{")
            for kind, items, text in c["forms"]:
                lines.append(f"    {{{KIND_ENUM[kind]}, {cpp_string(items)}}},  // {text}")
            lines.append("}};")
        lines.append("")
    lines.append("}  // namespace table")
    lines.append("")
    lines.append("/// Every spec command, sorted by key (so keys sharing a 2-character prefix are adjacent).")
    lines.append(f"inline constexpr std::array<CommandSpec, {len(commands)}> COMMANDS{{{{")
    for c in commands:
        name = c["key"]
        params = f"table::{name}_PARAMS" if c["params"] else "{}"
        forms = f"table::{name}_FORMS" if c["forms"] else "{}"
        lines.append(f"    {{{cpp_string(name)}, {params}, {forms}, {cpp_string(c['fixed_read'])}}},")
    lines.append("}};")
    lines.append("")
    lines.append(f"static_assert(COMMANDS.size() == {len(commands)});")
    lines.append("")
    lines.append("}  // namespace radio::cat::spec")
    return "\n".join(lines) + "\n"


def generate(spec_path):
    with open(spec_path, encoding="utf-8") as f:
        spec = json.load(f)
    if not isinstance(spec, dict) or not spec:
        raise SpecError("spec root must be a non-empty object")
    commands = [build_command(key, spec[key]) for key in sorted(spec)]
    return emit(commands, SPEC_REL)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="fail if the committed header is stale")
    args = parser.parse_args()

    header_path = os.path.join(REPO, HEADER_REL)
    try:
        text = generate(os.path.join(REPO, SPEC_REL))
    except SpecError as e:
        print(f"gen_cat_spec: {e}", file=sys.stderr)
        return 2

    if args.check:
        try:
            with open(header_path, encoding="utf-8", newline="") as f:
                current = f.read()
        except FileNotFoundError:
            current = ""
        if current != text:
            diff = difflib.unified_diff(current.splitlines(), text.splitlines(),
                                        HEADER_REL + " (committed)", HEADER_REL + " (generated)", lineterm="")
            print("\n".join(list(diff)[:60]))
            print(f"gen_cat_spec: {HEADER_REL} is stale; run python3 tools/gen_cat_spec.py", file=sys.stderr)
            return 1
        print(f"gen_cat_spec: {HEADER_REL} is up to date")
        return 0

    with open(header_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    print(f"gen_cat_spec: wrote {HEADER_REL}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
