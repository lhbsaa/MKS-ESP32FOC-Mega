[CmdletBinding()]
param(
    [switch]$Compile
)

$ErrorActionPreference = "Stop"
$root = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$failures = [System.Collections.Generic.List[string]]::new()

function Add-Failure {
    param([string]$Message)
    $failures.Add($Message)
}

$sketchRoots = @(
    (Join-Path $root "Test Code CN"),
    (Join-Path $root "Test Code EN")
)

$sketches = foreach ($sketchRoot in $sketchRoots) {
    Get-ChildItem -LiteralPath $sketchRoot -Directory |
        Where-Object { $_.Name -notlike "_backup*" -and $_.Name -notlike "_retired*" } |
        ForEach-Object {
            Get-ChildItem -LiteralPath $_.FullName -Filter "*.ino" |
                Select-Object -First 1
        }
}

foreach ($sketch in $sketches) {
    $content = Get-Content -Raw -LiteralPath $sketch.FullName
    $relativePath = [System.IO.Path]::GetRelativePath($root, $sketch.FullName)

    $codeOnly = [regex]::Replace($content, '(?s)/\*.*?\*/', '')
    if ($codeOnly -match "\bI2C0\b") {
        Add-Failure "${relativePath}: global name 'I2C0' collides with ESP32 I2C symbols — first I2C transaction crashes (StoreProhibited). Use 'I2Cone' (2026-12-30 bench finding)."
    }

    if ($content -match "voltage_limit\s*=\s*0\.5\b") {
        Add-Failure "${relativePath}: motor.voltage_limit = 0.5 clamps voltage_sensor_align in BLDCMotor::init() — current-sense alignment then fails ('too low current'). Keep voltage_limit >= voltage_sensor_align (2026-12-30 bench finding)."
    }

    if ($content -match "digitalWrite\(M_EN_PIN,\s*HIGH\)") {
        Add-Failure "${relativePath}: board_init must not enable the 10V rail before PWM pins are configured."
    }

    if ($content -match "motor\.init\(\);") {
        if ($content -notmatch "(?s)motor\.init\(\);\s*motor\.disable\(\);") {
            Add-Failure "${relativePath}: motor.init() must be followed by motor.disable() so UVLO is not bypassed."
        }

        if ($content -match "MANUAL_SENSOR_UPDATE") {
            Add-Failure "${relativePath}: closed-loop sketches must not double-update sensors."
        }
    }

    if ($content -match "motor\.initFOC\(") {
        if ($content -match "(?s)motor\.disable\(\);(?:(?!motor\.enable\(\)).)*?motor\.initFOC\(") {
            Add-Failure "${relativePath}: SimpleFOC 2.4.0+ alignSensor() does not enable the driver; motor.enable() must run after the last motor.disable() and before initFOC()."
        }

        if ($content -notmatch "foc_ready") {
            Add-Failure "${relativePath}: initFOC() result must gate motor output."
        }
        if ($content -match "(?m)^\s*motor\.initFOC\(\);") {
            Add-Failure "${relativePath}: initFOC() return value is ignored."
        }
        if ($content -notmatch "if\s*\(!foc_ready\)" -and $content -notmatch "if\s*\(foc_ready\s*&&") {
            Add-Failure "${relativePath}: loop must refuse output when FOC calibration is not ready (single-core: 'if(!foc_ready)'; dual-core: 'if(foc_ready && ...)' gate in the FOC task)."
        }
    }

    if ($content -match "MotionControlType::(velocity|angle)_openloop") {
        if ($content -notmatch "loopFOC\(\)") {
            Add-Failure "${relativePath}: SimpleFOC 2.4.0+ applies open-loop voltage in loopFOC(); a loop that only calls move() produces no output."
        }
    }

    if ($content -match "(?m)^\s*motor\.enable\(\);(\s*//[^\r\n]*)?\s*[\r\n]+\s*motor\.loopFOC\(\);") {
        Add-Failure "${relativePath}: motor.enable() resets all PID integrators (BLDCMotor::enable); guard it (e.g. if (motor.enabled == 0)) so it does not run every loop before loopFOC()."
    }

    if ($content -match "InlineCurrentSense") {
        if ($content -match "motor\.linkCurrentSense") {
            $linkIndex = $content.IndexOf("current_sense.linkDriver(&driver);")
            $initIndex = $content.IndexOf("current_sense.init();")
            if ($linkIndex -lt 0 -or $initIndex -lt 0 -or $linkIndex -gt $initIndex) {
                Add-Failure "${relativePath}: current_sense must link the driver before init()."
            }
        }
        if ($content -notmatch "class\s+BalancedInlineCurrentSense") {
            Add-Failure "${relativePath}: two-shunt sampling must reconstruct phase C."
        }
    }
}

$abiSketch = Join-Path $root "Test Code EN\6_AS5047P_ABI_example\6_AS5047P_ABI_example.ino"
$abiContent = Get-Content -Raw -LiteralPath $abiSketch
if ($abiContent -notmatch "enableInterrupts\(doA,\s*doB,\s*doI\)") {
    Add-Failure "6_AS5047P_ABI_example.ino: Index input is wired but its interrupt is not enabled."
}

$readme = Get-Content -Raw -LiteralPath (Join-Path $root "README.md")
if ($readme -match "supports dual motor control") {
    Add-Failure "README.md: Mega has only one onboard power stage and must not be advertised as a dual-motor board."
}

$cnNotes = Get-Content -Raw -LiteralPath (Join-Path $root "Test Code CN\修改说明.md")
if ($cnNotes -match "MANUAL_SENSOR_UPDATE.*改为\s*1") {
    Add-Failure "Test Code CN\修改说明.md: SimpleFOC loopFOC() already refreshes the sensor."
}

$hardwareNotes = Get-Content -Raw -LiteralPath (Join-Path $root "Hardware\MKS ESP32 FOC Mega 硬件与引脚配置表.md")
if ($hardwareNotes -match "M1\s*仅\s*2\s*路\s*PWM") {
    Add-Failure "Hardware notes: IO21 can provide an external M1 third PWM signal."
}

if ($Compile) {
    foreach ($sketch in $sketches) {
        $relativePath = [System.IO.Path]::GetRelativePath($root, $sketch.FullName)
        $output = & arduino-cli compile --clean --fqbn "esp32:esp32:esp32" --warnings all $sketch.DirectoryName 2>&1
        if ($LASTEXITCODE -ne 0) {
            Add-Failure "${relativePath}: Arduino compile failed."
        } else {
            $projectWarning = $output |
                Where-Object { $_ -match "warning:" -and $_ -match [regex]::Escape($root) } |
                Select-Object -First 1
            if ($null -ne $projectWarning) {
                Add-Failure "${relativePath}: Arduino compile emitted warning: $projectWarning"
            }
        }
    }
}

if ($failures.Count -gt 0) {
    Write-Host "FAIL: $($failures.Count) issue(s) found."
    $failures | ForEach-Object { Write-Host " - $_" }
    exit 1
}

Write-Host "PASS: all Mega sketch invariants are satisfied."
