# The tests in test/ are built by the unit_test component, not here.
# REQUIRES cannot depend on Kconfig (requirements are expanded before sdkconfig is loaded).
idf_component_register(SRCS "ButtonHandler.cpp" "MatrixButton.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES RadioCore Button TCA8418Handler RadioMacroManager)
