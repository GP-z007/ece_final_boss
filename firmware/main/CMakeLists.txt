# firmware/main/CMakeLists.txt
# Component CMake file — registers all source files in the main component.

idf_component_register(
    SRCS
        "main.c"
        "camera.c"
        "imu.c"
        "usb_cdc.c"
        "packet.c"
        "actuators.c"
        "alert.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_timer
        driver
        esp32-camera
        esp_tinyusb
)
