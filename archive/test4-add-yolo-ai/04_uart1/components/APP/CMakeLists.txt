idf_component_register(
    SRCS
        "APP_MOTOR/app_motor.c"
        "APP_TRACKING/app_tracking.c"
        "APP_USART/app_usart.c"
        "APP_CHASSIS/app_chassis.c"
    INCLUDE_DIRS
        "."
        "APP_MOTOR"
        "APP_TRACKING"
        "APP_USART"
        "APP_CHASSIS"
    REQUIRES
        driver
        esp_timer
        CF
        BSP
)

component_compile_options(-ffast-math -O3 -Wno-error=format -Wno-format)
