idf_component_register(SRCS "captive_portal.c" "cp_timers_codec.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES esp_wifi esp_netif esp_event esp_http_server nvs_flash esp_timer dns_server light_log
    EMBED_TXTFILES "root.html")
# 仅预压缩响应体, 不改 httpd 传输/连接配置(避免手机 captive portal WebView 白屏);
# 修改 root.html 后需重新生成: gzip -9 -n -c root.html > root.html.gz
target_add_binary_data(${COMPONENT_LIB} "root.html.gz" BINARY)
