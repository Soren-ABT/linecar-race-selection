param(
    [string]$Sdk = 'C:\TI\mspm0_sdk_2_10_00_04',
    [string]$Compiler = 'C:\TI\ti_cgt_arm_llvm_4.0.2.LTS',
    [ValidateSet(650,1000)][int]$RacePwmLimit = 650
)
$ErrorActionPreference = 'Stop'
$cc = Join-Path $Compiler 'bin/tiarmclang.exe'
$copy = Join-Path $Compiler 'bin/tiarmobjcopy.exe'
$source = Join-Path $Sdk 'source'
$device = Join-Path $source 'ti/devices/msp/m0p'
$driver = Join-Path $source 'ti/driverlib/lib/ticlang/m0p/mspm0g1x0x_g3x0x/driverlib.a'
$startup = Join-Path $device 'startup_system_files/ticlang/startup_mspm0g350x_ticlang.c'
$layout = Join-Path $device 'linker_files/ticlang/mspm0g3507.cmd'
foreach ($file in $cc, $copy, $driver, $startup, $layout) {
    if (!(Test-Path -LiteralPath $file)) { throw "Missing $file" }
}
Push-Location -LiteralPath $PSScriptRoot
try {
    $buildDir = if ($RacePwmLimit -eq 1000) { 'build/Race1000' } else { 'build' }
    $imageName = if ($RacePwmLimit -eq 1000) { 'LineCarG3507Race1000' } else { 'LineCarG3507' }
    $null = New-Item -ItemType Directory -Force -Path $buildDir
    $flags = @('-mcpu=cortex-m0plus','-march=thumbv6m','-mthumb','-mfloat-abi=soft',
        '-D__MSPM0G3507__','-DLINECAR_MSPM0','-DLINECAR_10CH_4IN','-std=c99','-O2','-gdwarf-3',
        '-Wall','-I.','-I../shared',"-I$source","-I$source/third_party/CMSIS/Core/Include")
    $flags += "-DCAR_H_PWM_LIMIT=$RacePwmLimit"
    $objects = @()
    foreach ($unit in @('MspBoard.c','../shared/main.c','../shared/Car.c','../shared/LineTracker.c','../shared/HRace.c','../shared/HNav.c','../shared/Mpu6050.c',
            '../shared/MpuBus.c','../shared/PID.c','../shared/Serial.c',$startup)) {
        $object = "$buildDir/$([IO.Path]::GetFileNameWithoutExtension($unit)).obj"
        & $cc @flags -c $unit -o $object
        if ($LASTEXITCODE -ne 0) { throw "Compilation failed for $unit" }
        $objects += $object
    }
    $image = "$buildDir/$imageName"
    $link = @("-l$driver",$layout,'-Wl,--stack_size=2048',"-Wl,-m,$image.map",'-Wl,--rom_model',
        '-Wl,--warn_sections',"-L$Compiler/lib",'-llibc.a','-o',"$image.out")
    & $cc '-Wl,-u,_c_int00' @objects @link
    if ($LASTEXITCODE -ne 0) { throw 'Link failed' }
    & $copy -O ihex "$image.out" "$image.hex"
    if ($LASTEXITCODE -ne 0) { throw 'HEX conversion failed' }
    Write-Output "MSPM0G3507 firmware: $PSScriptRoot/$image.out and .hex"
} finally {
    Pop-Location
}
