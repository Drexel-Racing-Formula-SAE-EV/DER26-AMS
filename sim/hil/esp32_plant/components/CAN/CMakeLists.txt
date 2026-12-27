# Author: Mahad Faisal* (2026)
idf_component_register(
    SRCS
        "mcp2515_driver.c"
    INCLUDE_DIRS
        "."
    PRIV_REQUIRES
        esp_driver_spi
        esp_driver_gpio
)