idf_component_register(
    SRCS "main.cpp"
         "task/ChassisControlTask.cpp" "task/VisionTask.cpp"
         "wifi/ESP32WiFi.cpp" "vision/UvcVision.cpp" "chassis/ChassisControl.cpp" "tool/tool.cpp"
    PRIV_INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_pcnt esp_event esp_http_server
                  esp_netif esp_timer esp_wifi freertos nvs_flash
                  espressif__esp-dl espressif__human_face_detect espressif__pedestrian_detect espressif__usb espressif__usb_host_uvc
    EMBED_TXTFILES "wifi/index.html"
)
