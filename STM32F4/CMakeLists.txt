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
set(CMAKE_PROJECT_NAME STM32F4)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} C ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Modules/Actuators/actuators.c
    Modules/BNO055/bno055.c
    Modules/GPS/gps_nmea.c
    Modules/PiLink/uart_protocol.c
    Modules/Buzzer/buzzer.c
    Modules/LoRa/sx127x.c
    Modules/INA226/ina226.c
    App/control.c
    App/heading_controller.c
    App/camera_pan.c
    App/confirm_button.c
    App/imu.c
    App/hw_test.c
    App/lora_beacon.c
    App/route_link.c
    App/shore_link.c
    App/event_queue.c
    App/battery.c
    App/lights.c
    App/front_motor.c
    App/txd_queue.c
    App/imu_watchdog.c
    App/i2c_bus.c
    App/diag_frame.c
    App/ui_pages.c
    Modules/ST7735/st7735.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Modules/Actuators
    Modules/BNO055
    Modules/GPS
    Modules/PiLink
    Modules/Buzzer
    Modules/LoRa
    Modules/INA226
    Modules/ST7735
    App
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    # From a preset (CMakePresets.json, HwTest): overrides of App/app_config.h
    ${VEDC_DEFINES}
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
