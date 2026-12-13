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
2-character prefix; KY's list of two set formats becomes two set forms.

**One-off corrections (`QUIRKS`):** each checks that the JSON still has the
problem it corrects, and fails as "stale" once the JSON is fixed.

| Key | JSON | Table |
|---|---|---|
| RX | `RX;` filed under `read`; supports set/answer | set form |
| TX | supports read, no read format | no read |
| ES | no formats ("Not supported on TS-590SG") | no forms, no params |
| RS | answer `RSP1` lacks `;` | `RSP1;` |
| EX | `[0000]` token; `value` width `"var"` | `padding` param; value 1–8 chars |
| IF | answer spells P14 once, width 2 | two positions |
| MR | P2 max 299, description lists 300–309; P15 width `"var"` | max 309; P15 0–8 chars |
| MW | P9 spelled once (width 2); P14 width 1 but spelled twice; P16 name typed number | P9P9; P14 `00`/`01`; P16 text 0–8 |
| RD, RU | set spells P1 4x, width 5 | five positions |
| RI | P3 width 1, enum `00`/`01` | enum `0`/`1` |
| TY | P2 width 2, const `"0"` | `"00"` |
| FV | P1 width `"4"` (string) | 4 |
| SS | P2 min/max are strings | 0–4 |
| CD2 | P1 has only `min_width`/`max_width` | 1–2 chars |
| SP, BD, BU | params no format uses (SP duplicate P3, BD/BU `P1_enum`) | dropped |

## Future Tools

Additional tools can be added here for:
- CAT command test generation
- Performance profiling helpers
- Static analysis utilities
