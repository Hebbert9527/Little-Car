param(
    [string]$Python = '',
    [switch]$SkipInstall
)
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$runtimeRoot = Join-Path $projectRoot '.runtime'
foreach ($name in @('tmp','pip-cache','mpl','pycache','cache')) {
    New-Item -ItemType Directory -Path (Join-Path $runtimeRoot $name) -Force | Out-Null
}
$taskTemp = Join-Path $runtimeRoot 'tmp'
$env:TEMP = $taskTemp
$env:TMP = $taskTemp
$env:TMPDIR = $taskTemp
$env:PIP_CACHE_DIR = Join-Path $runtimeRoot 'pip-cache'
$env:MPLCONFIGDIR = Join-Path $runtimeRoot 'mpl'
$env:PYTHONPYCACHEPREFIX = Join-Path $runtimeRoot 'pycache'
$env:XDG_CACHE_HOME = Join-Path $runtimeRoot 'cache'
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:PYTHONUTF8 = '1'

if (-not $Python) {
    $pythonCommand = Get-Command python.exe -ErrorAction SilentlyContinue
    if (-not $pythonCommand) { $pythonCommand = Get-Command python -ErrorAction SilentlyContinue }
    if ($pythonCommand) { $Python = $pythonCommand.Source }
}

$venvRoot = Join-Path $projectRoot '.venv'
$venvPython = Join-Path $venvRoot 'Scripts\python.exe'
if (-not (Test-Path -LiteralPath $venvPython)) {
    if (-not $Python -or -not (Test-Path -LiteralPath $Python)) {
        throw 'Python 3.10+ not found. Install Python or pass -Python "C:\Path\To\python.exe".'
    }
    & $Python -B -m venv --system-site-packages $venvRoot
    if ($LASTEXITCODE -ne 0) { throw 'Virtual environment creation failed.' }
}

$cfgPath = Join-Path $venvRoot 'pyvenv.cfg'
if (Test-Path -LiteralPath $cfgPath) {
    $cfg = Get-Content -LiteralPath $cfgPath -Raw
    $cfg.Replace('include-system-site-packages = false','include-system-site-packages = true') | Set-Content -LiteralPath $cfgPath -Encoding utf8
}

. (Join-Path $PSScriptRoot 'prepare_tk.ps1') -Python $venvPython
if ($SkipInstall) { return }

& $venvPython -B -m pip install --disable-pip-version-check --timeout 30 --retries 2 --cache-dir $env:PIP_CACHE_DIR -r (Join-Path $projectRoot 'requirements.txt')
if ($LASTEXITCODE -ne 0) { throw 'PC dependency installation failed.' }
Write-Host 'PC environment setup complete.'
