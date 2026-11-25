# Flashes a ClearCore over USB. -Erase erases all of the application flash first, including grblHAL settings.
param(
    [string]$Bin = "$PSScriptRoot\..\build\clearcore\grblHAL.bin",
    [switch]$Erase
)
$bossac = "$PSScriptRoot\..\lib\EnhancedClearCore\Tools\bossac\bossac.exe"
$Bin = (Resolve-Path $Bin -ErrorAction Stop).Path

function Find-Port([string]$ProductId) {
    $d = Get-CimInstance Win32_PnPEntity | Where-Object { $_.DeviceID -match "VID_2890&PID_$ProductId" -and $_.Name -match '\((COM\d+)\)' } | Select-Object -First 1
    if ($d -and $d.Name -match '\((COM\d+)\)') { $Matches[1] }
}

$boot = Find-Port '0022'
if (-not $boot) {
    $app = Find-Port '8022'
    if (-not $app) { throw 'No ClearCore found' }
    Write-Output "Entering bootloader on $app"
    $p = [System.IO.Ports.SerialPort]::new($app, 1200)
    try { $p.DtrEnable = $true; $p.Open(); Start-Sleep -Milliseconds 200; $p.DtrEnable = $false } catch { Write-Output $_.Exception.Message } finally { try { $p.Close() } catch {} }
    for ($i = 0; $i -lt 20 -and -not $boot; $i++) { Start-Sleep -Milliseconds 500; $boot = Find-Port '0022' }
    if (-not $boot) { throw 'Bootloader did not appear' }
}
Write-Output "Flashing $Bin via $boot"
$a = @('--info', "--port=$boot", '--usb-port', '--write', '--verify', '--offset=0x4000', '--reset')
if ($Erase) { $a += '--erase' }
& $bossac @a $Bin
if ($LASTEXITCODE) { throw "bossac failed: $LASTEXITCODE" }
for ($i = 0; $i -lt 20; $i++) { Start-Sleep -Milliseconds 500; if ($app = Find-Port '8022') { Write-Output "Running on $app"; exit 0 } }
throw 'Application port did not appear'
