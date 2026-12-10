# Tests for supertooth.
#
# Each test is a small executable that returns 0 on success and non-zero on
# failure (no framework; shared assertion/fixture helpers live in common/).
# Register a test with supertooth_add_test(); it adds the executable, the
# ctest entry, and the `tests` aggregate target dependency in one place.
#
#   supertooth_add_test(<name> [SOURCES <src>...] [DEFINES <def>...]
#                       [LIBS <lib>...])
#
# SOURCES defaults to <name>.c in the calling directory.

find_package(Threads REQUIRED)

add_custom_target(tests)

function(supertooth_add_test name)
    cmake_parse_arguments(ARG "" "" "SOURCES;DEFINES;LIBS" ${ARGN})
    if(NOT ARG_SOURCES)
        set(ARG_SOURCES ${name}.c)
    endif()
    add_executable(${name} ${ARG_SOURCES})
    target_include_directories(${name} PRIVATE ${PROJECT_SOURCE_DIR}/tests/common)
    target_link_libraries(${name} PRIVATE ${ARG_LIBS} supertooth_core Threads::Threads)
    if(ARG_DEFINES)
        target_compile_definitions(${name} PRIVATE ${ARG_DEFINES})
    endif()
    add_test(NAME ${name} COMMAND ${name})
    add_dependencies(tests ${name})
endfunction()

add_subdirectory(bredr)
add_subdirectory(cli)
add_subdirectory(ble)
add_subdirectory(dsp)
add_subdirectory(hci)
add_subdirectory(radio)
add_subdirectory(service)
