# Linux system integration for the privileged helpers (installed by
# src/apps/{hci,radio}_helper): polkit actions pinned to the installed helper
# paths, a polkit rule that lets the "supertooth" group run them without a
# password, the BirriaSDR udev rule, and (on a real `sudo cmake --install`)
# the group itself, with the user who ran sudo added to it.
include(GNUInstallDirs)

# polkit and udev only read fixed system directories, whatever the prefix.
set(SUPERTOOTH_POLKIT_DIR "/usr/share/polkit-1" CACHE PATH
    "polkit data directory (actions/ and rules.d/ are installed under it)")
set(SUPERTOOTH_UDEV_RULES_DIR "/usr/lib/udev/rules.d" CACHE PATH
    "udev rules directory (BirriaSDR USB access rule)")
option(SUPERTOOTH_SETUP_GROUP
    "On install as root (no DESTDIR): create the supertooth group and add $SUDO_USER to it" ON)

set(_policies io.supertooth.hci-helper.policy)
if(ENABLE_BIRRIASDR)
    list(APPEND _policies io.supertooth.radio-helper.policy)
endif()
# Each policy's exec.path must name the installed helper exactly, so it is
# generated at install time: `cmake --install --prefix X` moves the helpers.
foreach(_p IN LISTS _policies)
    install(CODE "
        set(SUPERTOOTH_HELPER_DIR \"\${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_LIBEXECDIR}/supertooth\")
        configure_file(\"${CMAKE_CURRENT_SOURCE_DIR}/${_p}\"
                       \"${CMAKE_CURRENT_BINARY_DIR}/${_p}\" @ONLY)
    ")
    install(FILES ${CMAKE_CURRENT_BINARY_DIR}/${_p}
        DESTINATION ${SUPERTOOTH_POLKIT_DIR}/actions)
endforeach()
install(FILES 60-supertooth.rules
    DESTINATION ${SUPERTOOTH_POLKIT_DIR}/rules.d)
if(ENABLE_BIRRIASDR)
    install(FILES 60-supertooth-birria.rules
        DESTINATION ${SUPERTOOTH_UDEV_RULES_DIR})
endif()

# Then make them the rules in force: a same-named /etc copy is set aside and
# udev is re-applied to attached dongles (see activate-system-rules.cmake.in).
set(SUPERTOOTH_INSTALLED_RULES
    "${SUPERTOOTH_POLKIT_DIR}/rules.d/60-supertooth.rules|/etc/polkit-1/rules.d/60-supertooth.rules")
set(SUPERTOOTH_UDEV_RULE "")
if(ENABLE_BIRRIASDR)
    set(SUPERTOOTH_UDEV_RULE "${SUPERTOOTH_UDEV_RULES_DIR}/60-supertooth-birria.rules")
    list(APPEND SUPERTOOTH_INSTALLED_RULES
        "${SUPERTOOTH_UDEV_RULE}|/etc/udev/rules.d/60-supertooth-birria.rules")
endif()
configure_file(activate-system-rules.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/activate-system-rules.cmake @ONLY)
install(SCRIPT ${CMAKE_CURRENT_BINARY_DIR}/activate-system-rules.cmake)

if(SUPERTOOTH_SETUP_GROUP)
    install(CODE [[
        set(_manual "sudo groupadd --system supertooth; sudo usermod -aG supertooth $USER")
        execute_process(COMMAND id -u OUTPUT_VARIABLE _uid
                        OUTPUT_STRIP_TRAILING_WHITESPACE)
        if(NOT "$ENV{DESTDIR}" STREQUAL "")
            message(STATUS "supertooth group: skipped (DESTDIR install)")
        elseif(NOT _uid STREQUAL "0")
            message(STATUS "supertooth group: not root; for passwordless BirriaSDR "
                           "and extended info run: ${_manual}")
        else()
            execute_process(COMMAND getent group supertooth
                            RESULT_VARIABLE _have OUTPUT_QUIET)
            if(NOT _have EQUAL 0)
                execute_process(COMMAND groupadd --system supertooth
                                RESULT_VARIABLE _rc)
                if(NOT _rc EQUAL 0)
                    message(WARNING "supertooth group: groupadd failed (${_rc})")
                endif()
            endif()
            set(_user "$ENV{SUDO_USER}")
            if(_user STREQUAL "" OR _user STREQUAL "root")
                message(STATUS "supertooth group: add users with "
                               "`sudo usermod -aG supertooth <user>`")
            else()
                execute_process(COMMAND id -nG ${_user} OUTPUT_VARIABLE _groups
                                OUTPUT_STRIP_TRAILING_WHITESPACE)
                separate_arguments(_groups)
                if("supertooth" IN_LIST _groups)
                    message(STATUS "supertooth group: ${_user} is already a member")
                else()
                    execute_process(COMMAND usermod -aG supertooth ${_user}
                                    RESULT_VARIABLE _rc)
                    if(_rc EQUAL 0)
                        message(STATUS "supertooth group: added ${_user}; log out and "
                                       "back in (or run `newgrp supertooth`) for "
                                       "passwordless BirriaSDR and extended info")
                    else()
                        message(WARNING "supertooth group: usermod failed (${_rc})")
                    endif()
                endif()
            endif()
        endif()
    ]])
endif()
