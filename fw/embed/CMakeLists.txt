cmake_minimum_required(VERSION 3.28 FATAL_ERROR)

project(luz)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_language(C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED on)
set(CMAKE_C_EXTENSIONS off)

set(EXECUTABLE ${PROJECT_NAME})
set(PLATFORM stm32g4 CACHE STRING "Firmware platform")
set(THIRD_PARTY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../third_party")
set(FLASHDB_DIR "${THIRD_PARTY_DIR}/FlashDB")
set(RTOS_DIR "${THIRD_PARTY_DIR}/FreeRTOS-Kernel")
set(FAL_DIR "${FLASHDB_DIR}/port/fal")
file(GLOB_RECURSE SENSOR_SOURCES CONFIGURE_DEPENDS sensors/*.c)
file(GLOB SENSOR_INCLUDES CONFIGURE_DEPENDS sensors/*/inc)
add_executable(${EXECUTABLE}.elf
  src/main.c
  src/control.c
  src/foc.c
  src/motion.c
  src/commands.c
  src/pid.c
  src/pwm.c
  src/storage.c
  src/app_tasks.c
  ${FLASHDB_DIR}/src/fdb.c
  ${FLASHDB_DIR}/src/fdb_kvdb.c
  ${FLASHDB_DIR}/src/fdb_utils.c
  ${FAL_DIR}/src/fal.c
  ${FAL_DIR}/src/fal_flash.c
  ${FAL_DIR}/src/fal_partition.c
  ${RTOS_DIR}/tasks.c
  ${RTOS_DIR}/queue.c
  ${RTOS_DIR}/list.c
  ${RTOS_DIR}/portable/MemMang/heap_4.c
  ${SENSOR_SOURCES}
)
target_include_directories(${EXECUTABLE}.elf PRIVATE inc ${SENSOR_INCLUDES}
  ${FLASHDB_DIR}/inc ${FAL_DIR}/inc
  ${RTOS_DIR}/include)
include(platform/${PLATFORM}/platform.cmake)
