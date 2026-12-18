cmake_minimum_required(VERSION 3.22)
project(Phao2 C ASM)
set(CMAKE_C_STANDARD 11)
# Startup, linker script, system and HAL config from CubeMX for the STM32F103C8 (base/), HAL and CMSIS in Drivers/.
set(BASE ${CMAKE_CURRENT_SOURCE_DIR}/base)
set(DRV ${CMAKE_CURRENT_SOURCE_DIR}/Drivers)
set(HAL ${DRV}/STM32F1xx_HAL_Driver)
add_executable(Phao2 main.c sx127x.c dronecan.c
  ${BASE}/startup_stm32f103xb.s
  ${BASE}/system_stm32f1xx.c
  ${BASE}/syscalls.c ${BASE}/sysmem.c)
foreach(module hal hal_rcc hal_rcc_ex hal_gpio hal_gpio_ex hal_dma hal_cortex hal_pwr hal_flash hal_flash_ex hal_spi hal_uart)
  target_sources(Phao2 PRIVATE ${HAL}/Src/stm32f1xx_${module}.c)
endforeach()
target_include_directories(Phao2 PRIVATE . ${BASE} ${HAL}/Inc
  ${DRV}/CMSIS/Include ${DRV}/CMSIS/Device/ST/STM32F1xx/Include)
target_compile_definitions(Phao2 PRIVATE USE_HAL_DRIVER STM32F103xB)
target_compile_options(Phao2 PRIVATE -mcpu=cortex-m3 -mthumb -Os -Wall -Wextra -ffunction-sections -fdata-sections)
target_link_options(Phao2 PRIVATE -mcpu=cortex-m3 -mthumb --specs=nano.specs --specs=nosys.specs
  -T${BASE}/STM32F103xx_FLASH.ld -Wl,--gc-sections -Wl,--print-memory-usage -Wl,-Map=Phao2.map)
target_link_libraries(Phao2 m)
set_target_properties(Phao2 PROPERTIES SUFFIX ".elf")
add_custom_command(TARGET Phao2 POST_BUILD
  COMMAND arm-none-eabi-objcopy -O ihex $<TARGET_FILE:Phao2> Phao2.hex
  COMMAND arm-none-eabi-objcopy -O binary $<TARGET_FILE:Phao2> Phao2.bin)
