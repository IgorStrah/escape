idf_component_register(
    SRCS "main.c" "vision.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_psram nvs_flash esp_wifi esp_netif esp_event esp_http_server esp_timer app_update mqtt
)
