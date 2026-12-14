idf_component_register(SRCS "main.cpp" "App.cpp" "AppTasks.cpp" "StatusLed.cpp"
                    INCLUDE_DIRS "."
                    REQUIRES RadioCore ButtonHandler ADCHandler EncoderHandler MultiEncoderHandler nvs_flash UsbCdc SerialHandler TCA8418Handler TCA9548Handler PCF8575Handler NvsManager Diagnostics driver RadioMacroManager CommonConstants WiFiManager TcpCatBridge)

# On-target test mode (CONFIG_RUN_UNIT_TESTS): app_main calls run_all_tests() from the
# unit_test component. REQUIRES cannot depend on Kconfig (requirements are expanded
# before sdkconfig is loaded), so the test runner is linked here instead. unit_test is
# always part of the build because every project component is included by default.
if(CONFIG_RUN_UNIT_TESTS)
    idf_component_get_property(unit_test_lib unit_test COMPONENT_LIB)
    target_link_libraries(${COMPONENT_LIB} PRIVATE ${unit_test_lib})
endif()