idf_component_register(
    SRCS "tests_main.cpp"
         "test_output_capture.cpp"
         "../ButtonHandler/test/test_button_handler.cpp"
         "../RadioCore/test/test_radiocat_handler.cpp"
         "../RadioCore/test/test_radiomanager_cat_commands.cpp"
         "../RadioCore/test/test_radio_tx_scheduler.cpp"
         "../RadioCore/test/test_power_session.cpp"
         "../RadioCore/test/test_band_tuner_policy.cpp"
         "../RadioCore/test/test_display_sink.cpp"
         "../RadioCore/test/test_panel_ui_controller.cpp"
         "../RadioCore/test/test_values_after_switch.cpp"
         "../RadioCore/test/test_openrrc.cpp"
         "../MultiEncoderHandler/test/test_multi_encoder_openrrc.cpp"
         "../MultiEncoderHandler/test/test_multi_menu_knob.cpp"
         "../MultiEncoderHandler/test/test_push_switch.cpp"
         "../RadioCore/test/CATTestUtils.cpp"
         "../CatParser/test/test_cat_parser.cpp"
         "../CatParser/test/test_cat_parser_utils.cpp"
         "../CatParser/test/test_cat_parser_frame.cpp"
         "../CommandHandlers/test/test_consolidated_command_handlers.cpp"
         "../RadioCore/test/test_cache.cpp"
         "../CommandHandlers/test/test_transverter_features.cpp"
         "../CommandHandlers/test/test_ui_tx_limit.cpp"
         "../CommandHandlers/test/test_extended_menu_values.cpp"
         "../EncoderHandler/test/test_encoder_handler.cpp"
         "../RadioMacroManager/test/test_radio_macro_manager.cpp"
         "../SerialHandler/test/test_serial_handler_queue.cpp"
         "../SerialHandler/mock/MockSerialHandler.cpp"
         "../TransmitControl/test/test_transmit_control.cpp"
         "../CatPorts/test/test_cat_ports.cpp"
         "../StateManager/test/test_query_bookkeeping.cpp"
         "../NvsManager/test/test_nvs_schema.cpp"
         "../StateManager/test/test_tone_function.cpp"
    INCLUDE_DIRS "include"
                 "../ButtonHandler/include"
                 "../SerialHandler/mock/include"
                 "../RadioCore/include"
                 "../RadioCore/test/include"
                 "../CatParser/include"
                 "../StateManager/include"
                 "../CommandHandlers/include"
                 "../EncoderHandler/include"
                 "../RadioMacroManager/include"
                 "../TransmitControl/include"
                 "../CatPorts/include"
    REQUIRES unity 
             ButtonHandler 
             SerialHandler
             ISerialChannel
             esp_driver_uart
             Button
             RadioCore 
             CatParser
             StateManager
             CommandHandlers
             EncoderHandler
             MultiEncoderHandler
             RadioMacroManager
             TransmitControl
             CatPorts
             NvsManager
)

# Add explicit include directories for the test files
target_include_directories(${COMPONENT_LIB} PRIVATE 
    "../ButtonHandler/test"
    "../RadioCore/test"
    "../CatParser/test"
    "../CommandHandlers/test"
    "../EncoderHandler/test"
    "../RadioMacroManager/test"
)

# Ensure Unity pulls in our config header to control output verbosity
target_compile_definitions(${COMPONENT_LIB} PRIVATE UNITY_INCLUDE_CONFIG_H)

# Also apply the config to the Unity component itself so it routes output
idf_component_get_property(UNITY_LIB unity COMPONENT_LIB)
if(UNITY_LIB)
    target_compile_definitions(${UNITY_LIB} PRIVATE UNITY_INCLUDE_CONFIG_H)
    target_include_directories(${UNITY_LIB} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
endif()

# Unity source files are vendored under CMock; apply config there too
idf_component_get_property(CMOCK_LIB cmock COMPONENT_LIB)
if(CMOCK_LIB)
    target_compile_definitions(${CMOCK_LIB} PRIVATE UNITY_INCLUDE_CONFIG_H)
    target_include_directories(${CMOCK_LIB} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
endif()
