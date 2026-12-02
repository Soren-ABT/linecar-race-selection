param(
    [switch]$Detail,
    [ValidateRange(40,100)][int]$Pace = 100,
    [ValidateRange(0,1000000)][int]$FirstSeed = 90,
    [ValidateRange(1,10000)][int]$Trials = 8,
    [switch]$ComparePrevious,
    [ValidateSet('Reference','Field')][string]$Environment='Reference',
    [ValidateSet('Legacy','Mixed')][string]$Population='Legacy',
    [ValidateRange(0,1000000)][int]$Replicate=0,
    [string]$Outline,
    [ValidateSet('Auto','Ball','Swivel')][string]$Caster='Auto',
    [ValidateSet('Dynamics','Kinematic')][string]$Model = 'Dynamics',
    [ValidateSet('Line','H1','H2','H3','H4')][string]$Route = 'Line',
    [ValidateSet('halls','halls_gyro','gyro_dropout')][string]$Feedback,
    [string]$TraceFile,
    [switch]$BenchCalibration,
    [string]$CalibrationLog,
    [string]$Odometry,
    [ValidateSet('straight','slalom','hairpin','false_marks','mixed_slip','chicane','tightening_sag','uk-test','uk-2022','uk-2024')][string]$Course,
    [ValidateRange(0.5,4.0)][double]$PrintScale=1.0,
    [ValidateRange(0.0,10.0)][double]$SpotDiameterMm=3.0,
    [ValidateRange(0.01,1.0)][double]$Coverage=0.30,
    [ValidateRange(1,1000)][int]$RacePwmLimit = 650,
    [ValidateRange(0.1,5.0)][double]$MassKg,
    [ValidateRange(-300,300)][double]$CgXmm,
    [ValidateRange(-100,100)][double]$CgYmm,
    [ValidateRange(0,250)][double]$CgHeightMm,
    [ValidateRange(-300,300)][double]$CasterXmm,
    [ValidateRange(-100,100)][double]$CasterYmm,
    [ValidateRange(0,2)][double]$GripMu,
    [ValidateRange(40,300)][double]$TrackMm,
    [ValidateRange(15,180)][double]$DiameterMm,
    [ValidateRange(30,1500)][double]$MotorLeftRpm,
    [ValidateRange(30,1500)][double]$MotorRightRpm,
    [ValidateRange(0.01,4)][double]$StallTorqueNm,
    [ValidateRange(10,250)][double]$DetectorLeadMm,
    [ValidateRange(2,35)][double]$DetectorPitchMm
)
$ErrorActionPreference = 'Stop'
if ($Outline) { $Outline=(Resolve-Path -LiteralPath $Outline).Path }
if ($CalibrationLog) {
    $CalibrationLog=$ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($CalibrationLog)
}
if ($TraceFile) {
    if (($Route -eq 'Line' -and !$Course) -or $Trials -ne 1 -or !$Feedback) { throw 'A trace requires one course, one trial and a feedback mode.' }
    $TraceFile = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($TraceFile)
}
Push-Location -LiteralPath $PSScriptRoot
try {
    $exe = Join-Path ([IO.Path]::GetTempPath()) ('linecar-track-' + [Guid]::NewGuid().ToString('N') + '.exe')
    if ($Route -ne 'Line' -and ($ComparePrevious -or $Model -eq 'Kinematic')) {
        throw 'H-course simulation uses Dynamics and includes the continuous-line baseline in its report.'
    }
    $options = @('--environment',$Environment.ToLowerInvariant(),'--model', $Model.ToLowerInvariant(), '--route', $Route.ToLowerInvariant(), '--pace', $Pace, '--first-seed', $FirstSeed, '--trials', $Trials)
    $options+=@('--population',$Population.ToLowerInvariant())
    if ($Replicate) { $options+=@('--replicate',$Replicate) }
    if ($Caster -ne 'Auto') { $options+=@('--caster',$Caster.ToLowerInvariant()) }
    if ($Outline) { $options+=@('--outline',$Outline) }
    $fields = [ordered]@{ MassKg='--mass-kg'; CgXmm='--cg-x-mm'; CgYmm='--cg-y-mm'
                          CgHeightMm='--cg-height-mm'; CasterXmm='--caster-x-mm'; CasterYmm='--caster-y-mm'; GripMu='--grip'
                          TrackMm='--track-mm'; DiameterMm='--diameter-mm'; MotorLeftRpm='--motor-left-rpm'
                          MotorRightRpm='--motor-right-rpm'; StallTorqueNm='--stall-nm'
                          DetectorLeadMm='--lead-mm'; DetectorPitchMm='--pitch-mm' }
    foreach ($key in $fields.Keys) {
        if ($PSBoundParameters.ContainsKey($key)) {
            if ($Model -eq 'Kinematic') { throw "Use -Model Dynamics with -$key." }
            $value = $PSBoundParameters[$key].ToString([Globalization.CultureInfo]::InvariantCulture)
            $options += @($fields[$key], $value)
        }
    }
    if ($Detail) { $options += '--detail' }
    if ($Feedback) { $options += @('--feedback',$Feedback) }
    if ($TraceFile) { $options += @('--trace',$TraceFile) }
    if ($BenchCalibration) { $options += '--bench-calibration' }
    if ($CalibrationLog) { $options += @('--calibration-log',$CalibrationLog) }
    if ($Odometry) { $options += @('--odom',$Odometry) }
    if ($Course) { $options += @('--course',$Course) }
    if ($Course -like 'uk-*') {
        $culture=[Globalization.CultureInfo]::InvariantCulture
        $options+=@('--printed',("data/ukmars/"+$Course+'.track'),'--print-scale',$PrintScale.ToString($culture),
                    '--spot-mm',$SpotDiameterMm.ToString($culture),'--coverage',$Coverage.ToString($culture))
    } elseif ($PSBoundParameters.ContainsKey('PrintScale') -or $PSBoundParameters.ContainsKey('SpotDiameterMm') -or $PSBoundParameters.ContainsKey('Coverage')) {
        throw 'Select a printed course to change print scale or optical spot settings.'
    }
    $versions = @('current')
    if ($ComparePrevious) { $versions += 'previous' }
    foreach ($version in $versions) {
        $tracker = '../shared/LineTracker.c'
        $flags = @('-DLINECAR_SIM','-DLINECAR_10CH_4IN',"-DCAR_H_PWM_LIMIT=$RacePwmLimit")
        if ($version -eq 'previous') {
            $tracker = 'previous_stable.c'
            $flags += @('-DLINECAR_BENCH_PREVIOUS','-DCAR_TURN_SPEED_KP=CAR_SPEED_KP','-DCAR_TURN_SPEED_KI=CAR_SPEED_KI')
        }
        & gcc -O2 -std=c99 -Wall -Wextra -Werror @flags -I../shared track_sim.c hcourse.c printed_track.c floor_grid.c field.c odometry_lab.c odometry_fit.c chassis.c chassis_test.c ../tools/host_diagnostics.c ../shared/Car.c ../shared/HRace.c ../shared/HNav.c $tracker ../shared/Mpu6050.c ../shared/PID.c -lm -o $exe
        if ($LASTEXITCODE -ne 0) { throw "Host compilation failed for $version" }
        if ($version -eq 'current') { & $exe @options }
        else { & $exe @options | Select-Object -Skip 1 }
        if ($LASTEXITCODE -ne 0) { throw "Control regression failed for $version" }
    }
} finally {
    if ($exe -and (Test-Path -LiteralPath $exe)) { Remove-Item -LiteralPath $exe }
    Pop-Location
}
