@echo off
setlocal enabledelayedexpansion
title ApexDrive Controller - Easy Installer

set "INSTALL_DIR=%LOCALAPPDATA%\ApexDrive"
echo ================================================================
echo   APEXDRIVE CONTROLLER - EASY INSTALLER
echo ================================================================
echo.
echo Installing to: "%INSTALL_DIR%"
if not exist "%INSTALL_DIR%" mkdir "%INSTALL_DIR%"

taskkill /F /IM apexdrive-server.exe >nul 2>&1

copy /Y "%~dp0apexdrive-server.exe" "%INSTALL_DIR%\apexdrive-server.exe" >nul
copy /Y "%~dp0ApexDrive.apk" "%INSTALL_DIR%\ApexDrive.apk" >nul
copy /Y "%~dp0ApexDriveTelemetry.cs" "%INSTALL_DIR%\ApexDriveTelemetry.cs" >nul

echo [1/4] Creating Desktop and Start Menu shortcuts...
powershell -NoProfile -Command "$ws = New-Object -ComObject WScript.Shell; $d = [Environment]::GetFolderPath('Desktop'); $s1 = $ws.CreateShortcut(\"$d\ApexDrive Server.lnk\"); $s1.TargetPath = '%INSTALL_DIR%\apexdrive-server.exe'; $s1.WorkingDirectory = '%INSTALL_DIR%'; $s1.Save(); $sm = [Environment]::GetFolderPath('Programs'); $s2 = $ws.CreateShortcut(\"$sm\ApexDrive Server.lnk\"); $s2.TargetPath = '%INSTALL_DIR%\apexdrive-server.exe'; $s2.WorkingDirectory = '%INSTALL_DIR%'; $s2.Save()"

echo [2/4] Creating Uninstaller...
(
  echo @echo off
  echo taskkill /F /IM apexdrive-server.exe ^>nul 2^>^&1
  echo del /Q "%%USERPROFILE%%\Desktop\ApexDrive Server.lnk" ^>nul 2^>^&1
  echo del /Q "%%APPDATA%%\Microsoft\Windows\Start Menu\Programs\ApexDrive Server.lnk" ^>nul 2^>^&1
  echo rmdir /S /Q "%INSTALL_DIR%"
  echo echo ApexDrive uninstalled.
  echo pause
) > "%INSTALL_DIR%\Uninstall.bat"

echo [3/4] Configuring Windows Firewall (UDP 9001, TCP 8000)...
powershell -NoProfile -Command "Start-Process netsh -ArgumentList 'advfirewall firewall add rule name=\"ApexDrive Server UDP 9001\" dir=in action=allow protocol=UDP localport=9001' -Verb RunAs -WindowStyle Hidden -Wait; Start-Process netsh -ArgumentList 'advfirewall firewall add rule name=\"ApexDrive Server HTTP 8000\" dir=in action=allow protocol=TCP localport=8000' -Verb RunAs -WindowStyle Hidden -Wait" >nul 2>&1

echo [4/4] Checking ViGEmBus Virtual Controller Driver...
reg query "HKLM\SYSTEM\CurrentControlSet\Services\ViGEmBus" >nul 2>&1
if errorlevel 1 (
  echo.
  echo [!] ViGEmBus driver is NOT installed yet!
  echo     Opening ViGEmBus download page so you can install it...
  start "" "https://github.com/nefarius/ViGEmBus/releases"
) else (
  echo     ViGEmBus driver is installed and ready!
)

echo.
echo ================================================================
echo   INSTALLATION COMPLETE!
echo   - Desktop shortcut created: "ApexDrive Server"
echo   - Android APK saved at: "%INSTALL_DIR%\ApexDrive.apk"
echo   - Web PWA URL is shown inside the ApexDrive Server app!
echo ================================================================
echo.
start "" "%INSTALL_DIR%\apexdrive-server.exe"
explorer "%INSTALL_DIR%"
pause
