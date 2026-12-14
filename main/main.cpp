#include "App.h"

extern "C" void app_main(void);
#ifdef CONFIG_RUN_UNIT_TESTS
extern "C" void run_all_tests(void); // unit_test component
#endif

namespace {
// Button test mode: set to true to log button key codes only, without any other functionality.
constexpr bool BUTTON_TEST_MODE = false;
} // namespace

void app_main()
{
#ifdef CONFIG_RUN_UNIT_TESTS
    run_all_tests();
#else
    // Built here, after ESP-IDF and the scheduler are up, and never destroyed: app_main
    // returns, but the tasks started below keep using it.
    static App app;

    if constexpr (BUTTON_TEST_MODE) {
        app.runButtonTestMode();
    }

    app.setup();
    app.startTasks();
#endif
}
