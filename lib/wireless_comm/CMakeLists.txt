idf_component_register(
    SRCS "src/websocket_server.c" "src/wifi_manager.c" "src/web_interface.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_http_server json nvs_flash esp_wifi
)