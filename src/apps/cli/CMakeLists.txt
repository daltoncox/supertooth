add_library(cli_common STATIC
    app_active_info.c
    app_active_info.h
    app_common.c
    app_common.h
    app_device_view.c
    app_device_view.h
    app_summary_view.c
    app_summary_view.h
    cli_modes.c
    cli_options.c
    cli_options.h
)

target_link_libraries(cli_common PUBLIC supertooth_core)
target_include_directories(cli_common PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# Multiplexed CLI: `supertooth <hybrid|le|bredr|devices|record> [options]`.
add_executable(supertooth
    supertooth.c
)

target_link_libraries(supertooth PRIVATE cli_common)

include(GNUInstallDirs)

install(TARGETS supertooth
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
