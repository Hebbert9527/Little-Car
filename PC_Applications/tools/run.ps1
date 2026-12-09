param(
    [ValidateSet('Live','Demo','Build','Test','FirmwareTest')][string]$Mode = 'Live',
    [string]$Port = '',
    [int]$Baud = 921600,
    [string]$BleAddress = 'C4:25:01:17:00:02',
    [string]$Gcc = '',
    [string]$Command = ''
)
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$stm32Root = Join-Path (Split-Path -Parent $projectRoot) 'STM32_Project'
Set-Location -LiteralPath $projectRoot

$pythonExe = Join-Path $projectRoot '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $pythonExe)) {
    $pythonCommand = Get-Command python.exe -ErrorAction SilentlyContinue
    if (-not $pythonCommand) { $pythonCommand = Get-Command python -ErrorAction SilentlyContinue }
    if (-not $pythonCommand) { throw 'Python 3.10 or newer is required. Install Python or add it to PATH.' }
    $pythonExe = $pythonCommand.Source
}

foreach ($folder in @('logs','.runtime','.runtime\mpl','.runtime\tmp','.runtime\pycache','.runtime\cache')) {
    New-Item -ItemType Directory -Path (Join-Path $projectRoot $folder) -Force | Out-Null
}
$env:MPLCONFIGDIR = Join-Path $projectRoot '.runtime\mpl'
$env:TEMP = Join-Path $projectRoot '.runtime\tmp'
$env:TMP = $env:TEMP
$env:TMPDIR = $env:TEMP
$env:PYTHONPYCACHEPREFIX = Join-Path $projectRoot '.runtime\pycache'
$env:XDG_CACHE_HOME = Join-Path $projectRoot '.runtime\cache'
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:PYTHONUTF8 = '1'

if ($Mode -in @('Live','Demo')) {
    . (Join-Path $PSScriptRoot 'prepare_tk.ps1') -Python $pythonExe
}

switch ($Mode) {
    'Live' {
        $logPath = Join-Path $projectRoot ('logs\live_' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff') + '.bin')
        $monitorArgs = @('-B','monitor.py','--log',$logPath)
        if ($Port) { $monitorArgs += @('--port',$Port,'--baud',"$Baud") }
        else { $monitorArgs += @('--ble',$BleAddress) }
        if ($Command) { $monitorArgs += @('--command',$Command) }
        & $pythonExe @monitorArgs
    }
    'Demo' { & $pythonExe -B monitor.py --demo }
    'Build' {
        $buildScript = Join-Path $stm32Root 'tools\build.py'
        if ($Gcc) { & $pythonExe -B $buildScript --gcc $Gcc }
        else { & $pythonExe -B $buildScript }
    }
    'Test' { & $pythonExe -B tools\test_python.py }
    'FirmwareTest' {
        $fwTestScript = Join-Path $stm32Root 'tests\run_cortex_tests.py'
        & $pythonExe -B $fwTestScript
    }
}
exit $LASTEXITCODE
