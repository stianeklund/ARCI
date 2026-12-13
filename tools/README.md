# Development Tools

This directory contains utilities for maintaining code quality and consistency.

## gen_cat_spec.py

**Purpose:** Generates `components/CatParser/include/CatSpecTable.h` from
`spec/ts590sg_cat_commands_v3.json`, the single source of truth for CAT commands.
The header is a `constexpr` table with one entry per spec key: its params (id,
type, width, range, enum/const values) and its set/read/answer forms.
`CatSpec.h` reads it (`validate`, `isReadForm`, `fixedReadFrame`, ...).
The header is committed, so spec changes show up as code in review.

**Usage:**
```bash
python3 tools/gen_cat_spec.py           # rewrite the header after editing the JSON
python3 tools/gen_cat_spec.py --check   # CI / pre-commit: fail if the header is stale
```

**Exit codes:** `0` ok; `1` `--check` found a stale header (a diff is printed);
`2` the JSON has something the generator does not understand (the message
names the command and field).

**What it checks:** unknown command/param keys or param types, formats that do
not match `supports`, unknown or split param references, params no format uses,
repeat counts that differ from the param width, enum/const values of the wrong
width, ranges that do not fit the width, and variable-width params that are not
last. Each of these fails the run.

**Spec types → `ParamType`:**

| Spec | Table |
|---|---|
| `number` with `min`/`max` | `Number` (`PaddedNumber` with `"padding": "space"`) |
| `number` without `max` (frequencies) | `Digits` |
| `number` with `value` (SM P1) | `Const` |
| `enum` | `Enum`; without values ("see MD") `Digits` |
| `const`, `character` (TY P1), `spaces` (IF P2) | `Const` |
| `signed` (IF P3) | `Signed` (`' '`, `'+'` or `'-'`, then digits) |
| `alias` (IF P7) | `Digits` |
| `text`, `string` | `Text` (printable ASCII except `;`) |

Format literals (selector digits such as `CD0P1;`, the space in `TC P1;`) are
kept as literals. Keys with a selector digit (CD0–CD2, VS0–VS4) share the
2-character prefix; a list of set formats (KY, SP) becomes one set form each.

**Param widths:** a fixed-width param has `width`; a variable-width text param
(CD2 P1, EX `value`, MR P15, MW P16) has `min_width` and `max_width` instead,
and must be the last param of its form.

**Spec errors:** the generator applies no per-command corrections. When it
rejects the JSON, or the JSON disagrees with the Kenwood manual, fix the JSON at
the source and regenerate.

## Future Tools

Additional tools can be added here for:
- CAT command test generation
- Performance profiling helpers
- Static analysis utilities
