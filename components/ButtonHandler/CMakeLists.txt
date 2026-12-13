# The tests in test/ are built by the unit_test component, not here.
# REQUIRES cannot depend on Kconfig (requirements are expanded before sdkconfig is loaded).
idf_component_register(SRCS "ButtonHandler.cpp" "MatrixButton.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES RadioCore Button TCA8418Handler RadioMacroManager)

# unit_test/tests_main.cpp tests CONFIG_RUN_UNIT_TESTS before anything includes
# sdkconfig.h and gets the macro only through this PUBLIC definition (unit_test
# requires ButtonHandler). Remove once tests_main.cpp includes sdkconfig.h itself.
if(CONFIG_RUN_UNIT_TESTS)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC CONFIG_RUN_UNIT_TESTS)
endif()
