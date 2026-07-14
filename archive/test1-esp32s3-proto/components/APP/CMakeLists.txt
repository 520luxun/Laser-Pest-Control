set(src_dirs
			APP_MOTOR
			IRTRACKING
            APP_USART)

set(include_dirs
			APP_MOTOR
			IRTRACKING
            APP_USART)

set(requires
			esp_timer
			CF
			BSP
            driver)

idf_component_register(SRC_DIRS ${src_dirs} INCLUDE_DIRS ${include_dirs} REQUIRES ${requires})

component_compile_options(-ffast-math -O3 -Wno-error=format=-Wno-format)