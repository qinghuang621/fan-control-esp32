idf_component_register(
    SRCS "app_canopen.c" "app_can.c" "app_cia402.c" "app_nvs.c" "app_neo.c" "app_led.c" "app_uwb.c" "app_web.c" "main.c"
    INCLUDE_DIRS "."
    EMBED_TXTFILES "index.html"
    EMBED_FILES "favicon.ico"
)
