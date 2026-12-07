cmake_minimum_required(VERSION 3.20)
project(task_scheduler_tests C)

enable_testing()

add_executable(task_scheduler_test
    task_scheduler_test.c
    ../Core/Sources/controllers/task_scheduler.c
)

target_include_directories(task_scheduler_test PRIVATE
    ../Core/Includes
)

target_compile_features(task_scheduler_test PRIVATE c_std_11)
if(MSVC)
    target_compile_options(task_scheduler_test PRIVATE /W4 /WX)
else()
    target_compile_options(task_scheduler_test PRIVATE -Wall -Wextra -Werror)
endif()

add_test(NAME task_scheduler_test COMMAND task_scheduler_test)

add_executable(sensor_filter_test
    sensor_filter_test.c
    ../Core/Sources/common/adc_accumulator.c
    ../Core/Sources/common/filter.c
    ../Core/Sources/common/calibration.c
    ../Core/Sources/sensors/motor_sensors.c
)

target_include_directories(sensor_filter_test PRIVATE
    ../Core/Includes
)

target_compile_features(sensor_filter_test PRIVATE c_std_11)
if(MSVC)
    target_compile_definitions(sensor_filter_test PRIVATE _USE_MATH_DEFINES)
    target_compile_options(sensor_filter_test PRIVATE /W4 /WX)
else()
    target_compile_options(sensor_filter_test PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(sensor_filter_test PRIVATE m)
endif()

add_test(NAME sensor_filter_test COMMAND sensor_filter_test)
