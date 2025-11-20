if(CONFIG_CD74HC4067)
	target_sources(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/cd74hc4067.c)
	target_include_directories(app PRIVATE ${CMAKE_CURRENT_LIST_DIR})
endif()

