# Author: Mahad Faisal* (2026)
idf_component_register(
    SRCS
        "main.c"
        "ams_can_decode.c"
    INCLUDE_DIRS
        "."
    REQUIRES
        CAN
        esp_event
        esp_http_server
        esp_netif
        esp_wifi
        freertos
        nvs_flash
)
