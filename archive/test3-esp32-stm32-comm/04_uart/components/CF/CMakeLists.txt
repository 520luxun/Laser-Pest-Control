set(include_dirs
			CONFIGURE)

set(requires
			esp_timer
            driver)

idf_component_register(INCLUDE_DIRS ${include_dirs} REQUIRES ${requires})
