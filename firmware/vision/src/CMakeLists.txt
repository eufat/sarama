idf_component_register(SRCS "main.cpp" INCLUDE_DIRS "." "../../sarama"
    PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_psram esp_timer esp_wifi
                  esp_http_server nvs_flash app_update esp_netif esp_event)
