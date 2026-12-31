idf_component_register(
    SRCS "main.c" "control.c" "link41.c" "camera_uart.c" "frame_parser.c" "dac8562.c" "laser_ctrl.c" "playback.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_uart esp_driver_ledc esp_driver_gpio esp_driver_gptimer esp_driver_spi hal esp_system esp_timer
)
