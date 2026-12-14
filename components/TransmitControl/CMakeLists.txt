idf_component_register(
    SRCS "TransmitOwnership.cpp" "ControlLease.cpp"
    INCLUDE_DIRS "include"
    REQUIRES "esp_common" "freertos" "log" "CatParser" "CommonConstants"
)
