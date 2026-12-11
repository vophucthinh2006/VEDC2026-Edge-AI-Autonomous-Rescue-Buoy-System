cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Proteus_F401)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Proteus 8's ELF loader reads only DWARF 2/3; GCC 14 defaults to DWARF 5 ("Abbreviation code '0' not found").
# Before any target, so main.c and the HAL/FreeRTOS objects all get it.
add_compile_options(-gdwarf-2 -gstrict-dwarf)
# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
# FreeRTOS ARM_CM3 port instead of CubeMX's ARM_CM4F: no FPU context in PendSV (soft float, see
# cmake/gcc-arm-none-eabi.cmake). Patched here because CubeMX rewrites cmake/stm32cubemx.
set(RTOS_PORT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/Port/ARM_CM3)   # copied from STM32Cube FW_F4 V1.28.3, outside Middlewares/ which CubeMX prunes
get_target_property(rtos_sources FreeRTOS SOURCES)
list(FILTER rtos_sources EXCLUDE REGEX "ARM_CM4F")
set_property(TARGET FreeRTOS PROPERTY SOURCES ${rtos_sources} ${RTOS_PORT_DIR}/port.c)
get_target_property(mx_includes stm32cubemx INTERFACE_INCLUDE_DIRECTORIES)
list(TRANSFORM mx_includes REPLACE ".*/ARM_CM4F$" "${RTOS_PORT_DIR}")
set_property(TARGET stm32cubemx PROPERTY INTERFACE_INCLUDE_DIRECTORIES ${mx_includes})

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    # Reused unchanged from the F407 firmware (design for reuse: no copy, no #ifdef)
    ../Modules/ST7735/st7735.c
    ../App/ui_pages.c
    ../App/confirm_button.c
    ../Modules/PiLink/uart_protocol.c
    ../App/txd_queue.c
    Core/Src/mini_printf.c   # replaces newlib's snprintf/vsnprintf, see the file
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ../Modules/ST7735
    ../App
    ../Modules/PiLink
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# No -u _printf_float here (the F407 keeps it): floats go through UiPages_Fixed, since newlib's
# float formatter calls abort() in Proteus' CM4 model.
