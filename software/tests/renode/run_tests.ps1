# Baut die Host-Unit-Tests mit dem STM32CubeIDE-ARM-GCC und fuehrt sie in Renode aus.
# Alternative, wenn kein Host-C-Compiler installiert ist. Mit Host-Compiler:
#   cmake -S software/tests -B build-tests; cmake --build build-tests; ctest --test-dir build-tests
param(
    [string]$Toolchain = "C:/ST/STM32CubeIDE_2.2.0/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740/tools/bin",
    [string]$Renode = "C:\Program Files\Renode\renode.exe"
)
$ErrorActionPreference = "Continue"
$sw = Resolve-Path "$PSScriptRoot\..\.."
$out = Join-Path $env:TEMP "fw-host-tests"
New-Item -ItemType Directory -Force $out | Out-Null

$tests = @{
    "task_scheduler_test" = @("tests/task_scheduler_test.c", "Core/Sources/controllers/task_scheduler.c")
    "sensor_filter_test"  = @("tests/sensor_filter_test.c", "Core/Sources/common/adc_accumulator.c",
                              "Core/Sources/common/filter.c", "Core/Sources/common/calibration.c",
                              "Core/Sources/sensors/motor_sensors.c")
    "config_store_test"   = @("tests/config_store_test.c", "Core/Sources/common/runtime_config.c",
                              "Core/Sources/common/config_store.c")
    "comm_frame_test"     = @("tests/comm_frame_test.c", "Core/Sources/comm/comm_frame.c")
    # Motion-Controller (C11): braucht die HAL-Header (sensor_controller.h), daher nur hier.
    "motion_controller_test" = @("tests/motion_controller_test.c",
                              "Core/Sources/controllers/motion_controller.c",
                              "Core/Sources/common/pi_controller.c")
}
# HAL-/CMSIS-Header fuer Tests, die Firmware-Header mit HAL-Abhaengigkeit einbinden.
$halFlags = @("-DUSE_HAL_DRIVER", "-DSTM32F103xB", "-DHSE_VALUE=12000000U",
              "-ICore/Includes/hardware", "-IDrivers/stm32f1xx_hal_driver/Inc",
              "-IDrivers/cmsis_device_f1/Include", "-IDrivers/CMSIS/Core/Include", "-Itests")
$failed = 0
Push-Location $sw
try {
    foreach ($name in $tests.Keys) {
        $elf = Join-Path $out "$name.elf"
        $log = Join-Path $out "$name.out"
        & "$Toolchain/arm-none-eabi-gcc" -mcpu=cortex-m3 -mthumb -std=gnu11 -O1 -g -Wall -Wextra -Werror `
            -ICore/Includes @halFlags --specs=nano.specs --specs=nosys.specs -u _printf_float `
            -T STM32F103C8TX_FLASH.ld "-Wl,--gc-sections" -ffunction-sections `
            Startup/startup_stm32f103c8tx.s tests/renode/retarget.c @($tests[$name]) -lm -o $elf 2>&1 | Out-Null
        if ($LASTEXITCODE -ne 0) { Write-Output "BUILD FAILED: $name"; $failed++; continue }
        Remove-Item $log -ErrorAction SilentlyContinue
        & $Renode --disable-gui --console -e "`$elf=@$elf; `$out=@$log; include @$PSScriptRoot\run.resc" | Out-Null
        $text = Get-Content $log -Raw -ErrorAction SilentlyContinue
        Write-Output "== $name"; Write-Output $text
        if (($text -notmatch "pass|: OK") -or ($text -match "ASSERT FAIL|EXIT [1-9]")) { $failed++ }
    }
} finally { Pop-Location }
if ($failed -ne 0) { Write-Output "$failed test(s) FAILED"; exit 1 }
Write-Output "all tests passed"
