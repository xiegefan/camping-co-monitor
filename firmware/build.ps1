# Build Camping CO Monitor Rev.C1 firmware using local NCS v3.4.3 toolchain
param(
    [switch]$Pristine,
    [string]$NcsRoot = "C:\ncs\v3.4.3",
    [string]$ToolchainRoot = "C:\ncs\toolchains\5f5ef0cea0"
)

$ErrorActionPreference = "Stop"
$AppDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$BuildDir = Join-Path $AppDir "build"

$env:Path = "$ToolchainRoot;$ToolchainRoot\mingw64\bin;$ToolchainRoot\bin;$ToolchainRoot\opt\bin;$ToolchainRoot\opt\bin\Scripts;$ToolchainRoot\nrfutil\bin;$ToolchainRoot\opt\zephyr-sdk\gnu\arm-zephyr-eabi\bin;" + $env:Path
$env:PYTHONPATH = "$ToolchainRoot\opt\bin;$ToolchainRoot\opt\bin\Lib;$ToolchainRoot\opt\bin\Lib\site-packages"
$env:NRFUTIL_HOME = "$ToolchainRoot\nrfutil\home"
$env:ZEPHYR_TOOLCHAIN_VARIANT = "zephyr/gnu"
$env:ZEPHYR_SDK_INSTALL_DIR = "$ToolchainRoot\opt\zephyr-sdk"
$env:ZEPHYR_BASE = Join-Path $NcsRoot "zephyr"
$env:CCACHE_DISABLE = "1"

$argsList = @("build", "-b", "nrf52840dk/nrf52840", "-d", $BuildDir, "--no-sysbuild", "-o=-j2")
if ($Pristine) { $argsList += @("-p", "always") }
$argsList += @($AppDir, "--", "-DCONFIG_COMPILER_SAVE_TEMPS=n")

Write-Host "Running: west $($argsList -join ' ')" -ForegroundColor Cyan
& west @argsList
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$hex = Join-Path $BuildDir "zephyr\zephyr.hex"
if (Test-Path $hex) {
    Write-Host "`nBuild succeeded! Flashable HEX: $hex" -ForegroundColor Green
}
