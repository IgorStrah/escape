idf_component_register(
    SRCS "main.c" "vision.cpp"
    INCLUDE_DIRS "."
    EMBED_FILES "data/ocec_p_s16.espdl"
    REQUIRES esp_driver_uart esp_driver_ledc esp_psram nvs_flash esp_wifi esp_netif esp_event esp_http_server esp_timer app_update mqtt
)
