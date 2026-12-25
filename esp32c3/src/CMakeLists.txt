idf_component_register(
	SRCS "main.c" "link.c" "net.c" "web.c" "ota.c" "gpsd.c"
	INCLUDE_DIRS "." "../../proto"
	EMBED_FILES "../www/index.html.gz"
)
