# -----------------------------------------------------------------------------
# Application sources (App / Services / Ecual) for the firmware build.
#
# Add ONE line at the very end of the CubeMX-generated Firmware/CMakeLists.txt:
#
#     include(cmake/app.cmake)
#
# CubeMX does not overwrite the root CMakeLists.txt when you re-generate code
# (it only rewrites cmake/stm32cubemx/), so this line is kept.
# -----------------------------------------------------------------------------
set(LF_ROOT ${CMAKE_CURRENT_LIST_DIR}/..)

set(LF_SOURCES
    # Application layer
    ${LF_ROOT}/App/app.c
    ${LF_ROOT}/App/mission.c
    # Services (middleware)
    ${LF_ROOT}/Services/cmd.c
    ${LF_ROOT}/Services/debounce.c
    ${LF_ROOT}/Services/log.c
    ${LF_ROOT}/Services/pid.c
    ${LF_ROOT}/Services/ring_buffer.c
    ${LF_ROOT}/Services/scheduler.c
    ${LF_ROOT}/Services/systime.c
    # ECU abstraction (device drivers + pure algorithms)
    ${LF_ROOT}/Ecual/color_algo.c
    ${LF_ROOT}/Ecual/color_sensor.c
    ${LF_ROOT}/Ecual/encoder.c
    ${LF_ROOT}/Ecual/line_algo.c
    ${LF_ROOT}/Ecual/line_sensor.c
    ${LF_ROOT}/Ecual/motor.c
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${LF_SOURCES})

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${LF_ROOT}/App
    ${LF_ROOT}/Services
    ${LF_ROOT}/Ecual
)

# Strict warnings for OUR code only (CubeMX/HAL code is left untouched).
set_source_files_properties(${LF_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-Wall;-Wextra;-Wshadow;-Wdouble-promotion")

# libm for fabsf/fminf (newlib)
target_link_libraries(${CMAKE_PROJECT_NAME} m)

# Print Flash/RAM usage after every build.
if(NOT CMAKE_SIZE)
    find_program(CMAKE_SIZE arm-none-eabi-size)
endif()
if(CMAKE_SIZE)
    add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        COMMENT "Memory usage:")
endif()
