idf_component_register(
    SRCS "main.c" "../../common/fonts/ui_fonts.c"
    INCLUDE_DIRS "." "../../common"
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-format-truncation)
