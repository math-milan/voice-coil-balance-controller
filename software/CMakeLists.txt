cmake_minimum_required(VERSION 3.20)

set(PROJECT_NAME MotorControll2)

# STM32F103C8T6 = Cortex-M3, STM32F103xB device family
set(MCPU "-mcpu=cortex-m3")
set(MFLOAT_ABI "")
set(RUNTIME_LIBRARY "--specs=nano.specs")
set(RUNTIME_LIBRARY_SYSCALLS "--specs=nosys.specs")

project(${PROJECT_NAME} C ASM)

# Debug mit -Og statt -O0: -O0 passt mit EEPROM-/Config-Modulen nicht mehr
# in den 64-KB-Flash des STM32F103C8; -Og bleibt gut debugbar.
set(CMAKE_C_FLAGS_DEBUG "-Og -g3" CACHE STRING "" FORCE)
set(CMAKE_ASM_FLAGS_DEBUG "-g3" CACHE STRING "" FORCE)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_EXECUTABLE_SUFFIX ".elf")

# Sources belonging to the application. Recursive, because the modules live in
# subfolders (common/, controllers/, hardware/, sensors/).
file(GLOB_RECURSE APP_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/Core/Sources/*.c"
)

file(GLOB SSD1306_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/Core/ThirdParty/STM32F103-SSD1306/Lib/*.c"
)

# STM32F1 HAL implementation files. The HAL configuration header controls
# which modules are enabled; compiling the driver sources makes their
# implementations available to the linker.
file(GLOB HAL_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/Drivers/stm32f1xx_hal_driver/Src/*.c"
)

# The HAL ships *_template.c files (timebase and MSP). They are not part of the
# build: they reference modules that are disabled in stm32f1xx_hal_conf.h and
# stm32f1xx_hal_msp_template.c would clash with our own MSP implementation.
list(FILTER HAL_SOURCES EXCLUDE REGEX "_template\\.c$")

set(PROJECT_SOURCES
    ${APP_SOURCES}
    ${SSD1306_SOURCES}
    ${HAL_SOURCES}
    "${CMAKE_SOURCE_DIR}/Startup/startup_stm32f103c8tx.s"
    "${CMAKE_SOURCE_DIR}/Drivers/cmsis_device_f1/Source/Templates/system_stm32f1xx.c"
)

add_executable(${PROJECT_NAME} ${PROJECT_SOURCES})

target_include_directories(${PROJECT_NAME} PRIVATE
    "${CMAKE_SOURCE_DIR}/Core/Includes"           # project headers (hardware/, common/, controllers/, sensors/)
    "${CMAKE_SOURCE_DIR}/Core/Includes/hardware"  # stm32f1xx_hal_conf.h (included flat by the HAL)
    "${CMAKE_SOURCE_DIR}/Core/ThirdParty/STM32F103-SSD1306/Lib"
    "${CMAKE_SOURCE_DIR}/Drivers/stm32f1xx_hal_driver/Inc"
    "${CMAKE_SOURCE_DIR}/Drivers/stm32f1xx_hal_driver/Inc/Legacy"
    "${CMAKE_SOURCE_DIR}/Drivers/cmsis_device_f1/Include"
    "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Core/Include"
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
    USE_HAL_DRIVER
    STM32F103xB
    HSE_VALUE=12000000U
)

if(MOTORCONTROLL2_RENODE_SIM_TEST)
    target_compile_definitions(${PROJECT_NAME} PRIVATE HAL_UART_MODULE_ENABLED)
endif()

target_compile_options(${PROJECT_NAME} PRIVATE
    ${MCPU}
    -mthumb
    -std=gnu11
    -ffunction-sections
    -fdata-sections
    -Wall
)

# Apply CPU flags to the assembly startup file too.
set_source_files_properties(
    "${CMAKE_SOURCE_DIR}/Startup/startup_stm32f103c8tx.s"
    PROPERTIES COMPILE_FLAGS "${MCPU} -mthumb"
)

set(LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/STM32F103C8TX_FLASH.ld")
target_link_options(${PROJECT_NAME} PRIVATE
    ${MCPU}
    -mthumb
    ${RUNTIME_LIBRARY}
    ${RUNTIME_LIBRARY_SYSCALLS}
    "-T${LINKER_SCRIPT}"
    "-Wl,-Map=${CMAKE_BINARY_DIR}/${PROJECT_NAME}.map"
    "-Wl,--gc-sections"
    -static
    -Wl,--start-group
    -lc
    -lm
    -Wl,--end-group
)

target_link_libraries(${PROJECT_NAME} PRIVATE)

if(CMAKE_SIZE)
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}>
        COMMENT "Print firmware size"
    )


# # Speicheranalyse nach jedem Build
# add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
#     COMMAND arm-none-eabi-size
#             --format=berkeley
#             $<TARGET_FILE:${PROJECT_NAME}>
#     COMMENT "Memory usage analysis"
# )

add_compile_options(
    -fstack-usage
    -Wstack-usage=512
    -Wframe-larger-than=256
)
endif()
