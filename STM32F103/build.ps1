param(
    [ValidateSet('LineCar10','LineCar','LineCar10Race1000')][string]$Target = 'LineCar10',
    [string]$Keil = 'D:\Program Files\Keil5\UV4\UV4.exe',
    [ValidateSet(650,1000)][int]$RacePwmLimit = 650
)
$ErrorActionPreference = 'Stop'
if ($RacePwmLimit -eq 1000) {
    if ($Target -eq 'LineCar') { throw 'The H-course sprint profile uses the ten-channel target.' }
    $Target = 'LineCar10Race1000'
}
if ($Target -eq 'LineCar10Race1000') {
    foreach ($dir in 'Objects10/Race1000','Listings10/Race1000') {
        $null = New-Item -Type Directory -Force -Path (Join-Path $PSScriptRoot $dir)
    }
}
$log = Join-Path ([IO.Path]::GetTempPath()) ('linecar-keil-' + [Guid]::NewGuid().ToString('N') + '.log')
$arguments = '-r "LineCar.uvprojx" -t "' + $Target + '" -o "' + $log + '"'
$process = Start-Process -FilePath $Keil -ArgumentList $arguments -WorkingDirectory $PSScriptRoot -WindowStyle Hidden -PassThru -Wait
if (!(Test-Path -LiteralPath $log)) { throw "Keil did not generate its build log ($($process.ExitCode))." }
$lines = Get-Content -LiteralPath $log
$lines | Select-String -Pattern 'Error\(s\)|Warning\(s\)|error:|warning:|Program Size' | ForEach-Object { $_.Line }
if ($process.ExitCode -gt 1 -or !($lines -match '0 Error\(s\)')) { throw "Keil build failed. Log $log" }
Write-Output "Keil build log $log"
