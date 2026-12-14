idf_component_register(
    SRCS "main.c" "control.c" "valves.c" "car.c" "car_can.c" "cars/audi_a6_c7.c"
         "ble.c" "ui.c" "settings.c" "console.c"
    INCLUDE_DIRS "."
)

# ---- BLE passkey (6 digits), kept out of git.
# Taken from the EVC_BLE_PASSKEY environment variable, else from the first line of ../ble_passkey.txt.
# With neither, the generic 111111 is used and the build warns. A C #warning would fail the build, since
# ESP-IDF compiles with -Werror, so the warning comes from here, from passkey.py under PlatformIO, from a
# #pragma message in ble.c, and from the firmware log at every boot.
set(evc_passkey_file "${CMAKE_CURRENT_LIST_DIR}/../ble_passkey.txt")
set(evc_passkey "$ENV{EVC_BLE_PASSKEY}")
set(evc_passkey_source "the EVC_BLE_PASSKEY environment variable")
if(evc_passkey STREQUAL "" AND EXISTS "${evc_passkey_file}")
    file(STRINGS "${evc_passkey_file}" evc_passkey LIMIT_COUNT 1)
    set(evc_passkey_source "ble_passkey.txt")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${evc_passkey_file}")
endif()
string(STRIP "${evc_passkey}" evc_passkey)

if(evc_passkey STREQUAL "")
    message(WARNING "No BLE passkey set, using the generic 111111. Anyone who knows it can pair while "
                    "the pairing window is open. Set EVC_BLE_PASSKEY or put 6 digits in ble_passkey.txt.")
    set(evc_passkey "111111")
    set(evc_passkey_is_default 1)
elseif(NOT evc_passkey MATCHES "^[0-9][0-9][0-9][0-9][0-9][0-9]$")
    message(FATAL_ERROR "The BLE passkey from ${evc_passkey_source} must be exactly 6 digits.")
else()
    set(evc_passkey_is_default 0)
endif()

# Drop leading zeros so the value is not read as an octal literal.
string(REGEX REPLACE "^0+([0-9])" "\\1" evc_passkey_number "${evc_passkey}")
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    EVC_BLE_PASSKEY=${evc_passkey_number}
    EVC_BLE_PASSKEY_IS_DEFAULT=${evc_passkey_is_default})
