set(src
    "src/mm_app_loadconfig.c"
    "src/mm_app_common.c"
    "src/main.c")

set(inc
    "src")

idf_component_register(SRCS ${src}
                       INCLUDE_DIRS ${inc}
                       EMBED_TXTFILES "src/portal.html"
                       PRIV_REQUIRES driver morselib mm_shims mmipal lwip esp_timer esp_http_server esp_hw_support nvs_flash)
