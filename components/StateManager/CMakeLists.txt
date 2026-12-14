idf_component_register(
    SRCS "RadioState.cpp"
    INCLUDE_DIRS "include"
    REQUIRES "esp_common" "CatParser" "CommonConstants" "TransmitControl"
)