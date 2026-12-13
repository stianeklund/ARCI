# CatParser

Unified CAT (Computer Aided Transceiver) protocol parser for Kenwood TS-590SG commands.

## Purpose

Parses CAT commands from both local (USB) and remote (radio) sources into structured `RadioCommand` objects. Replaces separate local/remote parsers with single unified implementation.

## Features

- Dual/Triple-source parsing (Local: USB & TCP, Remote from radio / RemoteRig)
- Command type inference (SET, READ, ANSWER)
- Multi-command message support (split on `;`)
- Parse error tracking with statistics
- Zero-copy string parsing with `string_view`

## Usage

```cpp
radio::CatParser parser;
parser.setErrorCallback([](std::string_view err) {
    ESP_LOGE(TAG, "Parse error: %.*s", err.size(), err.data());
});

parser.parseMessage("FA00014150000;MD2;", radio::CommandSource::Local,
    [](const radio::RadioCommand& cmd) {
        // Process each parsed command
    });

// Statistics
auto stats = parser.getStatistics();
ESP_LOGI(TAG, "Parsed: %zu, Errors: %zu", stats.totalMessagesParsed, stats.parseErrors);
```

## Command Format

- `FAxxxxxxxxxx;` - SET frequency (11 digits)
- `FA;` - READ frequency query
- `FA00014150000;` from radio - ANSWER (11 digits, 14.15 MHz)

## Dependencies

- `RadioCommand.h`: Command structure definition
- `ParserUtils.h`: String parsing utilities
- `CatSpec.h`: lookups and `validate(frame, kind)` over `CatSpecTable.h`, which
  `tools/gen_cat_spec.py` generates from `spec/ts590sg_cat_commands_v3.json`
  (do not edit it by hand; `--check` verifies it is current)
- `CatReadForms.h`: parameterised-read classification, derived from the spec table
- `CatSetFrame.h`: `parseSet(frame)` / `validateSet(frame)` cut a Set frame into its
  spec-checked fields; `formatSet(key, {values...})` (or `formatSet(parsedFields)`)
  rebuilds it in a fixed buffer. Handlers send the rebuilt frame, never the client's
  bytes; a Set the spec rejects is answered `?;`

## Testing

See `test/test_cat_parser.cpp` for unit tests.