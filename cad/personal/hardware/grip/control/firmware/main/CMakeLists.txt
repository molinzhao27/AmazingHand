idf_component_register(SRCS main.cpp controller.cpp INCLUDE_DIRS .
                       PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_driver_ledc esp_adc esp_timer)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
if(HAND_BENCH)
  target_compile_definitions(${COMPONENT_LIB} PRIVATE HAND_BENCH=1)
endif()
