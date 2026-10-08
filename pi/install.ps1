# Sets up the Raspberry Pi from your Windows laptop, in one go.
# Run it from PowerShell, in the top folder of this project:
#   powershell -ExecutionPolicy Bypass -File pi\install.ps1
# It is safe to run again if it stops part-way.
param([string]$User)
$ErrorActionPreference = 'Stop'
Set-Location (Split-Path $PSScriptRoot -Parent)

function Say($text) { Write-Host "`n=== $text ===" -ForegroundColor Cyan }
function Check($what) {
    if ($LASTEXITCODE -ne 0) {
        throw "$what did not work (code $LASTEXITCODE). Read the lines above this message, fix the problem, then run this script again. Running it again is safe."
    }
}
function PiIsUp {
    # Ask the Pi itself: it counts as "up" only when it accepts our key login. (A plain ping can be blocked.)
    $old = $ErrorActionPreference; $ErrorActionPreference = 'Continue'
    ssh @use -o BatchMode=yes -o ConnectTimeout=4 $pi 'true' 2>$null | Out-Null
    $ok = ($LASTEXITCODE -eq 0)
    $ErrorActionPreference = $old
    $global:LASTEXITCODE = 0
    return $ok
}
function PiAnswersPing { [bool](Test-Connection -ComputerName robot.local -Count 1 -Quiet -ErrorAction SilentlyContinue) }
function WaitFor($wantUp, $seconds, $ping = $false) {
    $end = (Get-Date).AddSeconds($seconds)
    while ((Get-Date) -lt $end) {
        if ($(if ($ping) { PiAnswersPing } else { PiIsUp }) -eq $wantUp) { return $true }
        Start-Sleep -Seconds 5
    }
    return $false
}

if (-not $User) { $User = Read-Host 'The user name you chose for the Pi in Raspberry Pi Imager' }
$pi  = "$User@robot.local"
$key = "$env:USERPROFILE\.ssh\id_ed25519_robot"
$ask = @('-o', 'StrictHostKeyChecking=accept-new')                  # first connection: use the password
$use = @('-i', $key, '-o', 'IdentitiesOnly=yes') + $ask             # after that: use the key

Say 'Step 1 of 6: looking for the Pi'
cmd /c "ssh-keygen -R robot.local >nul 2>&1"; $global:LASTEXITCODE = 0     # forget any older card
if (-not (WaitFor $true 120 $true)) {
    throw "The laptop cannot find 'robot.local'. Check that the Pi has power, that its green light is flashing, and that this laptop uses the same Wi-Fi as the Pi. Wait two minutes and run this script again."
}
Write-Host 'Found the Pi.'

Say 'Step 2 of 6: making a key, so you do not need the Pi password after this'
Write-Host 'If you are asked for a passphrase, press Enter twice to leave it empty.'
New-Item -ItemType Directory -Force "$env:USERPROFILE\.ssh" | Out-Null
if (-not (Test-Path $key)) { ssh-keygen -t ed25519 -f $key -C robot; Check 'Making the key' }
Write-Host "Next you type the Pi's password (this is the last time for a while)."
scp @ask "${key}.pub" "${pi}:robot-key.pub"; Check 'Copying the key to the Pi'
ssh @ask $pi "install -d -m 700 ~/.ssh && { echo; tr -d '\r' < ~/robot-key.pub; } >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys && rm ~/robot-key.pub"
Check 'Installing the key on the Pi'
ssh @use -o PasswordAuthentication=no -o BatchMode=yes $pi 'echo key login works'
Check 'Logging in with the key'

Say 'Step 3 of 6: running the setup program on the Pi (this takes a while)'
Write-Host 'It will ask for the Pi password again (for "sudo"), then for your Wi-Fi name and a new password for the Robot-Fallback network.'
scp @use pi/setup.sh pi/project.sh pi/verify.sh pi/lockdown.sh "${pi}:"; Check 'Copying the setup programs'
ssh -t @use $pi 'bash setup.sh && sudo reboot'
$code = $LASTEXITCODE
if ($code -ne 0 -and $code -ne 255) {
    throw "The setup program on the Pi stopped with an error (code $code). Read the lines above this message, fix the problem, then run this script again. Running it again is safe."
}

Say 'Step 4 of 6: waiting for the Pi to restart'
if (-not (WaitFor $false 90)) {
    throw "The Pi did not restart, so the setup program probably stopped early (code $code). Read the lines above, then run this script again."
}
Write-Host 'The Pi is restarting. Waiting for it to come back (up to 7 minutes)...'
if (-not (WaitFor $true 420)) { throw 'The Pi has not come back after 7 minutes. Unplug its power, plug it in again, wait two minutes, and run this script again.' }
Write-Host 'The Pi is back.'
Start-Sleep -Seconds 10

Say 'Step 5 of 6: installing the robot program'
Write-Host 'This shows a short code and a web address. Open the address in a browser on this laptop and type in the code.'
ssh -t @use $pi 'bash project.sh'; Check 'Installing the robot program'

Say 'Step 6 of 6: checking everything'
ssh -t @use $pi 'bash verify.sh'; Check 'The final check'

Write-Host "`nDONE. The Pi is ready." -ForegroundColor Green
Write-Host "To log in to it later:   ssh -i `"$key`" -o IdentitiesOnly=yes $pi"
Write-Host 'Optional last step, once you are happy that key login works: turn off password login. See section 1.3 of docs/build-guide.md.'
