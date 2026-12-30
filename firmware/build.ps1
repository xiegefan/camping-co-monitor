# Build Camping CO Monitor Rev.C1 firmware with MCUboot + BLE OTA DFU (NCS v3.4.3 sysbuild)
param(
    [switch]$Pristine,
    [string]$SigningKey = "E:\kingbort\HARDWARE\.keys\co_monitor_ec256.pem",
    [string]$NcsRoot = "C:\ncs\v3.4.3",
    [string]$ToolchainRoot = "C:\ncs\toolchains\5f5ef0cea0"
)

$ErrorActionPreference = "Stop"
$AppDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$BuildDir = Join-Path $AppDir "build"

if (-not (Test-Path $SigningKey)) {
    throw "Private MCUboot signing key not found: $SigningKey (copy your backed-up ECDSA-P256 .pem key here before building)"
}
$SigningKeyCmake = ($SigningKey -replace '\\', '/')

$env:Path = "$ToolchainRoot;$ToolchainRoot\mingw64\bin;$ToolchainRoot\bin;$ToolchainRoot\opt\bin;$ToolchainRoot\opt\bin\Scripts;$ToolchainRoot\nrfutil\bin;$ToolchainRoot\opt\zephyr-sdk\gnu\arm-zephyr-eabi\bin;" + $env:Path
$env:PYTHONPATH = "$ToolchainRoot\opt\bin;$ToolchainRoot\opt\bin\Lib;$ToolchainRoot\opt\bin\Lib\site-packages"
$env:NRFUTIL_HOME = "$ToolchainRoot\nrfutil\home"
$env:ZEPHYR_TOOLCHAIN_VARIANT = "zephyr/gnu"
$env:ZEPHYR_SDK_INSTALL_DIR = "$ToolchainRoot\opt\zephyr-sdk"
$env:ZEPHYR_BASE = Join-Path $NcsRoot "zephyr"
$env:CCACHE_DISABLE = "1"

# Clean stale build dir when requested or when switching from legacy non-sysbuild layout
if ($Pristine -or ((Test-Path (Join-Path $BuildDir "zephyr\zephyr.hex")) -and -not (Test-Path (Join-Path $BuildDir "domains.yaml")))) {
    if (Test-Path $BuildDir) {
        Write-Host "Cleaning build directory for fresh sysbuild..." -ForegroundColor Yellow
        Remove-Item -Recurse -Force $BuildDir
    }
}

$argsList = @("build", "-b", "nrf52840dk/nrf52840", "-d", $BuildDir, "--sysbuild", "-o=-j2")
if ($Pristine) { $argsList += @("-p", "always") }
$argsList += @($AppDir, "--", "-DCONFIG_COMPILER_SAVE_TEMPS=n")
if ($SigningKeyCmake -ne "E:/kingbort/HARDWARE/.keys/co_monitor_ec256.pem") {
    $argsList += "-DSB_CONFIG_BOOT_SIGNATURE_KEY_FILE=`"$SigningKeyCmake`""
}

Write-Host "Running: west $($argsList -join ' ')" -ForegroundColor Cyan
& west @argsList
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$mHex      = Join-Path $BuildDir "mcuboot\zephyr\zephyr.hex"
$aHex      = Join-Path $BuildDir "firmware\zephyr\zephyr.signed.hex"
$mergedHex = Join-Path $BuildDir "merged.hex"
$otaZip    = Join-Path $BuildDir "dfu_application.zip"
$otaBin    = Join-Path $BuildDir "firmware\zephyr\zephyr.signed.bin"
$mergePy   = Join-Path $NcsRoot "zephyr\scripts\build\mergehex.py"
$pyExe     = Join-Path $ToolchainRoot "opt\bin\python.exe"

foreach ($req in @($mHex, $aHex, $otaZip, $otaBin)) {
    if (-not (Test-Path $req)) {
        throw "Required build artifact missing: $req"
    }
}

# Remove any prior merged.hex before merging so stale outputs can never pass
if (Test-Path $mergedHex) { Remove-Item -Force $mergedHex }

& $pyExe $mergePy --overlap=error -o $mergedHex $mHex $aHex
if ($LASTEXITCODE -ne 0 -or -not (Test-Path $mergedHex)) {
    throw "Official mergehex.py failed to produce $mergedHex"
}

Write-Host "`n=== Build succeeded! ===" -ForegroundColor Green
Write-Host "  Signing Key (private EC256)    : $SigningKey" -ForegroundColor Yellow
Write-Host "  Factory SWD HEX (MCUboot + App): $mergedHex" -ForegroundColor Green
Write-Host "  BLE OTA Package (ZIP)          : $otaZip" -ForegroundColor Cyan
Write-Host "  BLE OTA Image   (signed BIN)   : $otaBin" -ForegroundColor Cyan
