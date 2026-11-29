cmake_minimum_required(VERSION 3.20)

set(PROJECT_NAME MotorControll2)

# STM32F103C8T6 = Cortex-M3, STM32F103xB device family
set(MCPU "-mcpu=cortex-m3")
set(MFLOAT_ABI "")
set(RUNTIME_LIBRARY "--specs=nano.specs")
set(RUNTIME_LIBRARY_SYSCALLS "--specs=nosys.specs")

project(${PROJECT_NAME} C ASM)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_EXECUTABLE_SUFFIX ".elf")

option(MOTORCONTROLL2_CURRENT_CONTROLLER_TEST
    "Build the standalone current-controller test entry point"
    OFF
)

option(MOTORCONTROLL2_RENODE_SIM_TEST
    "Build the Renode current-controller TCP simulation entry point"
    OFF
)

if(MOTORCONTROLL2_CURRENT_CONTROLLER_TEST AND MOTORCONTROLL2_RENODE_SIM_TEST)
    message(FATAL_ERROR "Select only one test firmware entry point")
endif()

# Sources belonging to the application. Recursive, because the modules live in
# subfolders (common/, controllers/, hardware/, sensors/).
file(GLOB_RECURSE APP_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/Core/Sources/*.c"
)

# Keep exactly one firmware entry point in the target.
list(FILTER APP_SOURCES EXCLUDE REGEX "/main\\.c$")
list(FILTER APP_SOURCES EXCLUDE REGEX "/test_main\\.c$")
list(FILTER APP_SOURCES EXCLUDE REGEX "/main_all_tests\\.c$")
list(FILTER APP_SOURCES EXCLUDE REGEX "/renode_sim_main\\.c$")
if(MOTORCONTROLL2_RENODE_SIM_TEST)
    list(APPEND APP_SOURCES "${CMAKE_SOURCE_DIR}/Core/Sources/renode_sim_main.c")
elseif(MOTORCONTROLL2_CURRENT_CONTROLLER_TEST)
    list(APPEND APP_SOURCES "${CMAKE_SOURCE_DIR}/Core/Sources/test_main.c")
else()
    list(APPEND APP_SOURCES "${CMAKE_SOURCE_DIR}/Core/Sources/main.c")
endif()

file(GLOB SSD1306_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/Core/ThirdParty/STM32F103-SSD1306/Lib/*.c"
)

# STM32F1 HAL implementation files. The HAL configuration header controls
# which modules are enabled; compiling the driver sources makes their
# implementations available to the linker.
file(GLOB HAL_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/*.c"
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
    "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32F1xx/Source/Templates/system_stm32f1xx.c"
)

add_executable(${PROJECT_NAME} ${PROJECT_SOURCES})

target_include_directories(${PROJECT_NAME} PRIVATE
    "${CMAKE_SOURCE_DIR}/Core/Includes"           # project headers (hardware/, common/, controllers/, sensors/)
    "${CMAKE_SOURCE_DIR}/Core/Includes/hardware"  # stm32f1xx_hal_conf.h (included flat by the HAL)
    "${CMAKE_SOURCE_DIR}/Core/ThirdParty/STM32F103-SSD1306/Lib"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32F1xx_HAL_Driver/Inc"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32F1xx_HAL_Driver/Inc/Legacy"
    "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32F1xx/Include"
    "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Include"
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
    USE_HAL_DRIVER
    STM32F103xB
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
