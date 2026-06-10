idf_component_register(
    SRCS
        "main.c"
        "can_frame.c"
        "pad_sim.c"
        "socketcand_server.c"
    INCLUDE_DIRS "."
    REQUIRES
        protocol_examples_common
        nvs_flash
        esp_wifi
        esp_netif
        esp_event
        esp_timer
)
