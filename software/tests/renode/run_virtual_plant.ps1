# Fuehrt die unveraenderte Firmware in Renode gegen die virtuelle Strecke aus
# (siehe docs/virtual-plant-renode.md).
#
#   powershell -File software/tests/renode/run_virtual_plant.ps1 [-Scenario position_step,overcurrent] [-NoBuild]
#
# Baut Motor- und Sprungantwort-Applikation (build/renode-motor, build/renode-step),
# erzeugt die Probe-Dateien aus den ELFs, startet je Szenario eine Renode-Instanz
# und wertet Plant-Log, UART-Telemetrie und Zusammenfassung mit analyze.py aus.
# Ergebnisse: build/renode-vp/{results.json,junit.xml,<szenario>.*}.
# Exitcode 1, sobald eine Assertion fehlschlaegt (xfail-Szenarien ausgenommen).
param(
    [string[]]$Scenario = @(),
    [switch]$NoBuild,
    [int]$MaxParallel = 4,
    [int]$TimeoutSeconds = 900,
    [string]$Toolchain = "C:/ST/STM32CubeIDE_2.2.0/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740/tools/bin",
    [string]$Renode = "C:\Program Files\Renode\renode.exe",
    [string]$Python = "python"
)
$ErrorActionPreference = "Continue"

$sw = (Resolve-Path "$PSScriptRoot\..\..").Path -replace '\\', '/'
$vp = "$sw/tests/renode/virtual_plant"
$out = "$sw/build/renode-vp"
New-Item -ItemType Directory -Force $out 2>&1 | Out-Null

# --- Werkzeuge -----------------------------------------------------------
$plugins = Split-Path (Split-Path (Split-Path $Toolchain))
$extra = @($Toolchain)
foreach ($pattern in "*ninja*", "*cmake*") {
    $dir = Get-ChildItem $plugins -Directory -Filter $pattern -ErrorAction SilentlyContinue |
        ForEach-Object { Join-Path $_.FullName "tools\bin" } | Where-Object { Test-Path $_ } | Select-Object -First 1
    if ($dir) { $extra += $dir }
}
$env:PATH = ($extra -join ";") + ";" + $env:PATH
$gdb = "$Toolchain/arm-none-eabi-gdb.exe"
$nm = "$Toolchain/arm-none-eabi-nm.exe"

# --- Standalone-Plant gegen analytische Werte -----------------------------
Write-Output "== Standalone-Plant (plant_reference.py)"
& $Python "$vp/plant_reference.py" "$out/plant_reference.csv"
if ($LASTEXITCODE -ne 0) { Write-Output "Standalone-Plant: FEHLGESCHLAGEN"; exit 1 }

# --- Firmware bauen ------------------------------------------------------
# Sprungantwort-App passt mit -O0 nicht in 64 KB Flash -> -Os (DWARF bleibt per -g).
$apps = @{ motor = 1; step = 2 }
$opt = @{ motor = ""; step = " -Os" }
$elfs = @{}
foreach ($app in $apps.Keys) {
    $build = "$sw/build/renode-$app"
    if (-not $NoBuild) {
        Write-Output "== Build $app (APPLICATION=$($apps[$app]))"
        & cmake -S $sw -B $build -G Ninja "-DCMAKE_TOOLCHAIN_FILE=cubeide-gcc.cmake" "-DCMAKE_BUILD_TYPE=Debug" `
            "-DCMAKE_C_FLAGS=-DAPPLICATION=$($apps[$app])$($opt[$app])" 2>&1 | Out-Null
        if ($LASTEXITCODE -ne 0) { Write-Output "CMake-Konfiguration fehlgeschlagen ($app)"; exit 1 }
        & cmake --build $build 2>&1 | Out-Null
        if ($LASTEXITCODE -ne 0) { Write-Output "Build fehlgeschlagen ($app)"; exit 1 }
    }
    $elf = Get-ChildItem $build -Filter *.elf | Select-Object -First 1
    if (-not $elf) { Write-Output "kein ELF in $build"; exit 1 }
    $elfs[$app] = $elf.FullName -replace '\\', '/'

    & $Python "$vp/make_probes.py" $gdb $elfs[$app] $app "$out/probes_$app.resc"
    if ($LASTEXITCODE -ne 0) { Write-Output "make_probes fehlgeschlagen ($app)"; exit 1 }
}
$seqLine = & $nm $elfs["motor"] | Select-String ' adc_regular_sequence$' | Select-Object -First 1
if (-not $seqLine) { Write-Output "Symbol adc_regular_sequence nicht gefunden"; exit 1 }
$adcSeqAddr = "0x" + ($seqLine.Line -split ' ')[0]

# --- Szenarien vorbereiten ----------------------------------------------
$files = Get-ChildItem "$vp/scenarios" -Filter *.resc | Sort-Object Name
if ($Scenario.Count -gt 0) { $files = $files | Where-Object { $Scenario -contains $_.BaseName } }
if (-not $files) { Write-Output "keine Szenarien ausgewaehlt"; exit 1 }

$params = "$vp/plant_params.json"
$jobs = @()
foreach ($f in $files) {
    $name = $f.BaseName
    $app = "motor"
    $m = Select-String -Path $f.FullName -Pattern '^:\s*app:\s*(\w+)' | Select-Object -First 1
    if ($m) { $app = $m.Matches[0].Groups[1].Value }
    $base = "$out/$name"
    Remove-Item "$base.*" -ErrorAction SilentlyContinue

    @"
plant: VirtualPlant.VcbPlant @ sysbus 0x50000000
    tim1: tim1
    adc: adc1
    parameters: "$params"
"@ | Set-Content -Encoding ascii "$base.plant.repl"

    @"
`$plantcs=@$vp/virtual_plant.cs
`$mcurepl=@$vp/stm32f103_virtual_plant.repl
`$elf=@$($elfs[$app])
`$plantrepl=@$base.plant.repl
`$probes=@$out/probes_$app.resc
`$plantlog=@$base.plant.csv
`$uartlog=@$base.uart.bin
`$summary=@$base.summary.json
`$adcseqaddr=$adcSeqAddr
include @$vp/virtual_plant.resc
include @$($f.FullName -replace '\\', '/')
quit
"@ | Set-Content -Encoding ascii "$base.run.resc"
    $jobs += [pscustomobject]@{ Name = $name; Base = $base; Proc = $null; Start = $null; Wall = 0.0 }
}

# --- Renode-Instanzen ausfuehren ----------------------------------------
Write-Output "== $($jobs.Count) Szenario(s), max. $MaxParallel parallel"
$pending = [System.Collections.Queue]::new($jobs)
$running = @()
while ($pending.Count -gt 0 -or $running.Count -gt 0) {
    while ($pending.Count -gt 0 -and $running.Count -lt $MaxParallel) {
        $j = $pending.Dequeue()
        $j.Start = Get-Date
        $j.Proc = Start-Process -FilePath $Renode -PassThru -WindowStyle Hidden `
            -ArgumentList @("--disable-gui", "--console", "--plain", "-e", "`"include @$($j.Base).run.resc`"") `
            -RedirectStandardOutput "$($j.Base).renode.log" -RedirectStandardError "$($j.Base).renode.err"
        $running += $j
        Write-Output "   gestartet: $($j.Name)"
    }
    Start-Sleep -Milliseconds 500
    foreach ($j in @($running)) {
        $elapsed = ((Get-Date) - $j.Start).TotalSeconds
        if ($j.Proc.HasExited -or $elapsed -gt $TimeoutSeconds) {
            if (-not $j.Proc.HasExited) {
                Write-Output "   TIMEOUT: $($j.Name) nach $TimeoutSeconds s"
                Stop-Process -Id $j.Proc.Id -Force -ErrorAction SilentlyContinue
            }
            $j.Wall = [math]::Round($elapsed, 1)
            Write-Output "   beendet:   $($j.Name) ($($j.Wall) s)"
            $running = @($running | Where-Object { $_ -ne $j })
        }
    }
}
$wall = @{}
foreach ($j in $jobs) { $wall[$j.Name] = $j.Wall }
$wall | ConvertTo-Json | Set-Content -Encoding ascii "$out/wall_times.json"

# --- Auswertung -----------------------------------------------------------
& $Python "$vp/analyze.py" $out @($jobs | ForEach-Object { $_.Name })
$rc = $LASTEXITCODE
Write-Output "Ergebnisse: $out/results.json, $out/junit.xml"
if ($rc -ne 0) { Write-Output "VIRTUAL PLANT: FEHLGESCHLAGEN"; exit 1 }
Write-Output "VIRTUAL PLANT: OK"
exit 0
