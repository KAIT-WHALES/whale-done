@echo off
setlocal EnableExtensions
chcp 65001 >nul
cd /d "%~dp0"

set "WAIT_ON_EXIT=0"
echo %CMDCMDLINE% | findstr /I /R " /c " >nul 2>&1
if not errorlevel 1 set "WAIT_ON_EXIT=1"
if /I "%~1"=="--pause" set "WAIT_ON_EXIT=1"
if /I "%~1"=="--no-pause" set "WAIT_ON_EXIT=0"

where powershell.exe >nul 2>&1
if errorlevel 1 (
    >&2 echo PowerShell not found
    set "EXIT_CODE=2"
    goto :finalize
)

powershell.exe -NoProfile -NonInteractive -ExecutionPolicy Bypass -Command ^
  "$ErrorActionPreference='Stop';" ^
  "function Get-Lego { $s=usbipd state|ConvertFrom-Json; $d=@($s.Devices|Where-Object{($_.Description -match 'LEGO|DFU|SPIKE|MINDSTORMS' -or $_.InstanceId -match 'VID_0694') -and $_.BusId}|Sort-Object BusId); if(-not $d){return $null}; $f=@($d|Where-Object{$_.Description -match 'DFU'}); if($f){$f[0]}else{$d[0]} };" ^
  "Write-Host 'Detecting LEGO USB device...';" ^
  "$dev=Get-Lego; if(-not $dev){ Write-Host 'ERROR: LEGO USB not found. Hub is not connected.' -ForegroundColor Red; exit 3 };" ^
  "Write-Host ('USB_BUSID='+$dev.BusId+'  '+$dev.Description);" ^
  "if($dev.ClientIPAddress){ Write-Host ('Already attached: '+$dev.ClientIPAddress); exit 0 };" ^
  "$ErrorActionPreference='Continue'; usbipd bind --busid $dev.BusId 2>$null | Out-Null; $ErrorActionPreference='Stop';" ^
  "Write-Host 'Attaching to WSL...';" ^
  "Start-Process -FilePath 'usbipd' -ArgumentList @('attach','--wsl','--busid',$dev.BusId,'--auto-attach') -WindowStyle Hidden;" ^
  "$ok=$false; for($i=0;$i -lt 20;$i++){ Start-Sleep -Seconds 1; $dev=Get-Lego; if($dev -and $dev.ClientIPAddress){ Write-Host ('USB attach OK (BUSID='+$dev.BusId+')'); $ok=$true; break } };" ^
  "if(-not $ok){ Write-Host 'ERROR: attach timed out. Check usbipd / admin rights.' -ForegroundColor Red; exit 4 }"

set "EXIT_CODE=%errorlevel%"

:finalize
if /I "%WAIT_ON_EXIT%"=="1" (
    echo.
    echo Press any key to close...
    pause >nul
)
exit /b %EXIT_CODE%
