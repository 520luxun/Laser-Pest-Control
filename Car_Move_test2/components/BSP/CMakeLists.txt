set(src_dirs
            LED
			KEY
			EXIT
			BSP_MOTOR
			BSP_I2C
	        BSP_UART
	        BSP_IR_REMOTE)

set(include_dirs
            LED
			KEY
			EXIT
			BSP_MOTOR
			BSP_I2C
	        BSP_UART
	        BSP_IR_REMOTE)

set(requires
			esp_timer
			CF
	        driver)

idf_component_register(SRC_DIRS ${src_dirs} INCLUDE_DIRS ${include_dirs} REQUIRES ${requires})

component_compile_options(-ffast-math -O3 -Wno-error=format=-Wno-format)
