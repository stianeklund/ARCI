# unit_test

Unity test runner for the ARCI components.

## Purpose

Builds every component test file into one library and runs them on target.
`main` links it only when `CONFIG_RUN_UNIT_TESTS=y`; `app_main` then calls
`run_all_tests()` instead of starting the firmware.

## Contents

- **tests_main.cpp**: `run_all_tests()`; runs each suite and reports failures per suite and per test
- **test_tracker.h**: Test execution tracking and statistics
- **test_hooks.h**: `RUN_TEST` override that records failing test names
- **unity_config.h**: Unity framework configuration
- **test_output_capture.cpp**: Utilities for capturing stdout/stderr in tests

## Adding Tests

Test files live in `components/<Component>/test/` and have no CMakeLists of
their own:

1. Add the file to `SRCS` in `unit_test/CMakeLists.txt` (and the component to
   `REQUIRES` if it is not there yet).
2. End the file with a runner that calls `RUN_TEST` for each test:

   ```cpp
   #include "unity.h"
   #include "test_hooks.h"

   void test_my_component_initializes() {
       MyComponent comp;
       TEST_ASSERT_EQUAL(ESP_OK, comp.initialize());
   }

   extern "C" void run_my_component_tests(void) {
       RUN_TEST(test_my_component_initializes);
   }
   ```

3. Declare the runner in `tests_main.cpp` and call it from `run_all_tests()`
   through `runTestSuiteWithFailureTracking()`.

Each test builds its own instances (RadioManager, MacroStorage, ...) so no
state carries over from one test to the next.

## Running Tests

There is no `idf.py test` in ESP-IDF v6. Tests run on target:

```bash
idf.py menuconfig          # Unit Testing -> enable CONFIG_RUN_UNIT_TESTS
idf.py build flash monitor # results print on the serial monitor
```

## Kconfig

- `RUN_UNIT_TESTS`: build the firmware as the test runner (default off)

## Dependencies

- ESP-IDF Unity framework
