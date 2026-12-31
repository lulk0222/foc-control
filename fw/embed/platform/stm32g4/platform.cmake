set(ROOT_DIR "${THIRD_PARTY_DIR}")

set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)

set(CPU_FLAGS
-mcpu=cortex-m4
-mthumb
-mfpu=fpv4-sp-d16
-mfloat-abi=hard
-g
)

add_library(hal_periph_lib
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ex.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_gpio.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_cortex.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_fdcan.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc_ex.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr_ex.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_spi.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_dma.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_adc.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_adc_ex.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_tim.c
     ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_tim_ex.c

     )

target_compile_options(hal_periph_lib
  PUBLIC ${CPU_FLAGS}
  PRIVATE -O2 -ffunction-sections -fdata-sections
)

file(GLOB PLATFORM_SOURCES CONFIGURE_DEPENDS
  ${CMAKE_CURRENT_LIST_DIR}/src/*.c
  ${CMAKE_CURRENT_LIST_DIR}/src/*.s
)
set(RTOS_PORT_DIR "${RTOS_DIR}/portable/GCC/ARM_CM4F")
target_sources(${EXECUTABLE}.elf PRIVATE ${PLATFORM_SOURCES} ${RTOS_PORT_DIR}/port.c)
target_include_directories(${EXECUTABLE}.elf PRIVATE ../config ${RTOS_PORT_DIR})

add_custom_command(TARGET ${EXECUTABLE}.elf POST_BUILD
  COMMAND arm-none-eabi-objcopy -O binary ${EXECUTABLE}.elf ${EXECUTABLE}.bin
  COMMAND arm-none-eabi-objcopy -O ihex ${EXECUTABLE}.elf ${EXECUTABLE}.hex
)

add_custom_target(flash
  COMMAND JLinkExe -device STM32G431CB -if SWD -speed 4000 -autoconnect 1 -ExitOnError 1 -CommanderScript ${CMAKE_CURRENT_LIST_DIR}/flash.jlink
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  USES_TERMINAL
)
add_dependencies(flash ${EXECUTABLE}.elf)

target_link_libraries(${EXECUTABLE}.elf hal_periph_lib m)

target_compile_definitions(hal_periph_lib PUBLIC
  STM32G431xx
  HAL_MODULE_ENABLED
)

target_include_directories(hal_periph_lib PUBLIC
  ${CMAKE_CURRENT_LIST_DIR}/inc
  ${ROOT_DIR}/STM32CubeG4/Drivers/CMSIS/Core/Include/
  ${ROOT_DIR}/STM32CubeG4/Drivers/CMSIS/Device/ST/STM32G4xx/Include/
  ${ROOT_DIR}/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Inc/
)

target_link_options(${EXECUTABLE}.elf PRIVATE
  ${CPU_FLAGS}
  -T${CMAKE_CURRENT_LIST_DIR}/stm32g431cbtx.ld
  -specs=nano.specs
  -lc
  -lnosys
  -nostartfiles
  -Wl,--gc-sections
  -Wl,-Map=${PROJECT_NAME}.map,--cref
)

target_compile_options(${EXECUTABLE}.elf PRIVATE
${CPU_FLAGS}
$<$<COMPILE_LANGUAGE:C>:-O2>
-ffunction-sections
-fdata-sections
)
