idf_component_register(
    SRCS "main.c" "input.c" "touch.c" "../../common/link.c" "../../common/syscfg.c" "../../common/p4.c" "../../common/lcd.c" "../../common/hub.c" "../../common/pad.c" "../../common/devtest.c" "../../common/topbar.c" "../../common/transition.c" "../../common/png_out.c" "../../common/shot.c" "../../common/emoji.c" "../../common/theme.c" "storage.c" "enhance.c" "library.c" "audio.c" "stretch.c" "decoders.c" "ui.c" "remote.c" "video.c" "mp4.c" "pictures.c" "inbox_conv.c" "../../common/inbox.c" "../../common/mp4w.c"
         "lib/pngle/pngle.c" "lib/pngle/miniz.c" "lib/gifdec/gifdec.c"
         "../../common/gfx.c" "../../common/fonts/ui_fonts.c"
    INCLUDE_DIRS "." "lib" "../../common"
    EMBED_FILES "soundfont.sf2"
)
# Third-party single-header libraries produce a few harmless warnings
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-unused-function -Wno-unused-variable -Wno-maybe-uninitialized -Wno-format-truncation)
