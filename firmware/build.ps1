# Build the firmware with arm-none-eabi-gcc and produce ELF + Intel HEX.
#
#   pwsh -File build.ps1
#   pwsh -File build.ps1 -Gcc "C:\path\to\arm-none-eabi-gcc.exe"
#
# Requires only a bare-metal ARM GCC toolchain (no HAL, no CubeMX needed).

param(
    [string]$Gcc = "arm-none-eabi-gcc.exe"
)

$ErrorActionPreference = 'Stop'
$bin     = Split-Path -Parent (Get-Command $Gcc -ErrorAction SilentlyContinue).Source
if (-not $bin) { $bin = Split-Path -Parent $Gcc }
$objcopy = Join-Path $bin 'arm-none-eabi-objcopy.exe'
$sizer   = Join-Path $bin 'arm-none-eabi-size.exe'

Push-Location $PSScriptRoot
try {
    $args = @(
        '-mcpu=cortex-m3', '-mthumb', '-O2', '-g', '-ffreestanding',
        '-ffunction-sections', '-fdata-sections',
        '-Wall',
        '-nostdlib', '-T', 'stm32f103c8.ld',
        'startup_stm32f103c8.s', 'main.c', 'modbus_rtu.c',
        '-Wl,--gc-sections', '-Wl,-Map=temp_loop.map',
        '-Wl,--start-group', '-lgcc', '-Wl,--end-group',
        '-o', 'temp_loop.elf'
    )
    & $Gcc @args
    if ($LASTEXITCODE -ne 0) { throw "gcc failed: $LASTEXITCODE" }

    & $objcopy -O ihex temp_loop.elf temp_loop.hex
    if ($LASTEXITCODE -ne 0) { throw "objcopy failed: $LASTEXITCODE" }

    & $sizer temp_loop.elf
    Get-Item temp_loop.hex | Select-Object Name, Length, LastWriteTime
}
finally {
    Pop-Location
}
