idf_component_register(
    SRCS "cam_main.c"
    INCLUDE_DIRS "." "../../../common" "../../../../include"
    REQUIRES driver esp_http_server esp_wifi esp_netif esp_event nvs_flash
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)

