idf_component_register(
    SRCS "MultiEncoderHandler.cpp" "PushSwitch.cpp"
    INCLUDE_DIRS "include"
    REQUIRES SimpleQuadratureEncoder PCF8575Handler RadioCore QuadratureDecoder CatParser
)