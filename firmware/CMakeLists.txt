cmake_minimum_required(VERSION 3.20)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
project(flight_computer C ASM)

option(FC_ENABLE_FAULT_INJECTION "Test builds only: allow CAN commands that crash or hang the firmware" OFF)

set(T ${CMAKE_SOURCE_DIR}/third_party)
set(HAL ${T}/stm32f4xx-hal-driver)
if(NOT EXISTS ${HAL})
  message(FATAL_ERROR "Run firmware/scripts/fetch_deps.sh first")
endif()

set(MCU -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
add_compile_options(${MCU} -ffunction-sections -fdata-sections -g3)
add_compile_definitions(STM32F405xx USE_HAL_DRIVER HSE_VALUE=8000000U
  FC_ENABLE_FAULT_INJECTION=$<BOOL:${FC_ENABLE_FAULT_INJECTION}>)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_FLAGS_RELEASE "-O2")

set(HAL_MODULES hal hal_cortex hal_rcc hal_rcc_ex hal_gpio hal_dma hal_pwr hal_pwr_ex hal_flash
    hal_spi hal_i2c hal_uart hal_can hal_tim hal_tim_ex hal_iwdg hal_sd ll_sdmmc)
list(TRANSFORM HAL_MODULES PREPEND ${HAL}/Src/stm32f4xx_)
list(TRANSFORM HAL_MODULES APPEND .c)

add_library(third_party OBJECT
  ${HAL_MODULES}
  ${T}/cmsis-device-f4/Source/Templates/system_stm32f4xx.c
  ${T}/cmsis-device-f4/Source/Templates/gcc/startup_stm32f405xx.s
  ${T}/FreeRTOS-Kernel/tasks.c ${T}/FreeRTOS-Kernel/queue.c ${T}/FreeRTOS-Kernel/list.c
  ${T}/FreeRTOS-Kernel/portable/GCC/ARM_CM4F/port.c
  ${T}/FreeRTOS-Kernel/portable/MemMang/heap_4.c
  ${T}/fatfs/source/ff.c)
target_include_directories(third_party SYSTEM PUBLIC
  ${HAL}/Inc ${T}/cmsis-device-f4/Include ${T}/CMSIS_6/CMSIS/Core/Include
  ${T}/FreeRTOS-Kernel/include ${T}/FreeRTOS-Kernel/portable/GCC/ARM_CM4F ${T}/fatfs/source)
target_include_directories(third_party PUBLIC app/inc)
target_compile_options(third_party PRIVATE -w)

file(GLOB SRC CONFIGURE_DEPENDS app/src/*.c common/src/*.c common/generated/*.c)
add_executable(fc.elf ${SRC})
target_link_libraries(fc.elf PRIVATE third_party m)
target_include_directories(fc.elf PRIVATE app/inc common/include common/generated)
target_compile_options(fc.elf PRIVATE -Wall -Wextra -Werror -Wdouble-promotion)
target_link_options(fc.elf PRIVATE ${MCU} -T${CMAKE_SOURCE_DIR}/app/STM32F405RG.ld
  --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=fc.map
  -Wl,--print-memory-usage -Wl,--fatal-warnings -Wl,--no-warn-rwx-segments)
set_target_properties(fc.elf PROPERTIES LINK_DEPENDS ${CMAKE_SOURCE_DIR}/app/STM32F405RG.ld)
add_custom_command(TARGET fc.elf POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O ihex fc.elf fc.hex
  COMMAND ${CMAKE_OBJCOPY} -O binary fc.elf fc.bin)
