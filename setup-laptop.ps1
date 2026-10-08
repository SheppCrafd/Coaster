# Sets up this Windows laptop for the project, in one go.
# Run it from PowerShell, in the top folder of the project:
#   powershell -ExecutionPolicy Bypass -File setup-laptop.ps1
# It is safe to run again.
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$env:PIP_DISABLE_PIP_VERSION_CHECK = '1'

function Say($text) { Write-Host "`n=== $text ===" -ForegroundColor Cyan }
function Check($what) {
    if ($LASTEXITCODE -ne 0) { throw "$what did not work (code $LASTEXITCODE). Read the lines above this message." }
}
function RefreshPath {
    $env:Path = [Environment]::GetEnvironmentVariable('Path', 'Machine') + ';' + [Environment]::GetEnvironmentVariable('Path', 'User')
}
function HasPython {
    try { $v = & python --version 2>&1; return ($LASTEXITCODE -eq 0 -and "$v" -match 'Python 3\.(1[0-9]|[2-9][0-9])') } catch { return $false }
}

Say 'Step 1 of 4: allowing PowerShell to run the project scripts'
try { Set-ExecutionPolicy -Scope CurrentUser -ExecutionPolicy RemoteSigned -Force } catch { Write-Host 'Could not change this setting; carrying on.' }

Say 'Step 2 of 4: checking Python'
if (-not (HasPython)) {
    Write-Host 'Python 3.10 or newer was not found. Installing Python...'
    winget install --id Python.Python.3.13 -e --accept-package-agreements --accept-source-agreements
    Check 'Installing Python'
    RefreshPath
    if (-not (HasPython)) { throw 'Python was installed, but this window cannot see it yet. Close PowerShell, open a new window, and run this script again.' }
}
python --version

Say 'Step 3 of 4: installing the project packages (a few minutes)'
if (-not (Test-Path .venv-rl\Scripts\python.exe)) { python -m venv .venv-rl; Check 'Making the Python workspace' }
$py = (Resolve-Path .venv-rl\Scripts\python.exe).Path
& $py -m pip install -q -r sim/rl/requirements-rl.txt -r analysis/requirements.txt -r requirements-dev.txt; Check 'Installing the simulation packages'
& $py -m pip install -q trimesh manifold3d shapely numpy-stl usd-core; Check 'Installing the 3D-design packages'

Say 'Step 4 of 4: checking that everything works'
& $py -m unittest discover -s tests; Check 'The self-check'

$scad = if ($env:OPENSCAD) { $env:OPENSCAD } else { (Get-Command openscad -ErrorAction SilentlyContinue).Source }
Write-Host "`nDONE. The software is ready." -ForegroundColor Green
Write-Host 'In every new PowerShell window, start by switching the workspace on:   .venv-rl\Scripts\Activate.ps1'
if (-not $scad) {
    Write-Host "`nOne thing is left, and only for making the 3D-printable parts: OpenSCAD 2025 or later." -ForegroundColor Yellow
    Write-Host 'Download a "Development Snapshot" from https://openscad.org/downloads.html#snapshots , unzip it, then tell the project where it is:'
    Write-Host '   $env:OPENSCAD = "C:\path\to\openscad.exe"'
}
