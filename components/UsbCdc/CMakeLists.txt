idf_component_register(SRCS "UsbCdc.cpp" "CdcSerialHandler.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES freertos ISerialChannel
                       PRIV_REQUIRES tinyusb)