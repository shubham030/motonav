idf_component_register(
    SRCS
        "main.cpp"
        "ble_telemetry.cpp"
        "ota.cpp"
        "sdlog.cpp"
        "imu/mpu6050.cpp"
        "imu/bmp180.cpp"
        "imu/hmc5883l.cpp"
        "gps/nmea_gps.cpp"
        "rtc/sw_i2c.cpp"
        "rtc/ds3231.cpp"
    INCLUDE_DIRS "."
    REQUIRES driver bt nvs_flash app_update fatfs sdmmc esp_driver_sdspi
)
