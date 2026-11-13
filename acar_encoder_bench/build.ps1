param(
    [Parameter(Mandatory)]
    [string] $ToolchainBin
)

$ErrorActionPreference = 'Stop'
$gcc = Join-Path (Resolve-Path -LiteralPath $ToolchainBin).Path 'arm-none-eabi-gcc.exe'
$objcopy = Join-Path (Split-Path $gcc) 'arm-none-eabi-objcopy.exe'
$project = Split-Path $PSScriptRoot
Push-Location -LiteralPath $project
try {
    $hal = 'Drivers/STM32H7xx_HAL_Driver'
    $sources = @(
        'acar_encoder_bench/main.c'
        'Core/Startup/startup_stm32h753zitx.s'
        'Core/Src/system_stm32h7xx.c'
        'Core/Src/syscalls.c'
        'Core/Src/sysmem.c'
    )
    $sources += Get-ChildItem "$hal/Src/*.c" | ForEach-Object { "$hal/Src/$($_.Name)" }
    $flags = @(
        '-mcpu=cortex-m7', '-mthumb', '-mfpu=fpv5-d16', '-mfloat-abi=hard',
        '-DSTM32H753xx', '-DUSE_HAL_DRIVER', '-DUSE_PWR_LDO_SUPPLY',
        '-ICore/Inc', "-I$hal/Inc", "-I$hal/Inc/Legacy",
        '-IDrivers/CMSIS/Device/ST/STM32H7xx/Include', '-IDrivers/CMSIS/Include',
        '-Og', '-g3', '-Wall', '-Wextra', '-ffunction-sections', '-fdata-sections',
        '--specs=nano.specs', '--specs=nosys.specs',
        '-TSTM32H753ZITX_FLASH.ld', '-Wl,--gc-sections', '-static'
    )
    $elf = 'acar_encoder_bench/acar_encoder_bench.elf'
    & $gcc @flags @sources '-o' $elf
    if ($LASTEXITCODE -ne 0) { throw "GCC failed with exit code $LASTEXITCODE" }
    & $objcopy '-O' 'ihex' $elf 'acar_encoder_bench/acar_encoder_bench.hex'
    if ($LASTEXITCODE -ne 0) { throw "objcopy failed with exit code $LASTEXITCODE" }
}
finally {
    Pop-Location
}
