# Author: Mahad Faisal* (2026)
idf_component_register(
    SRCS
        "main.c"
    INCLUDE_DIRS "."
    REQUIRES plant_model CAN freertos
)