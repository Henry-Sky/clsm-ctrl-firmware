@echo off
setlocal
call "%~dp0common.bat"

set "MODE=run"
if /i "%~1"=="--debug" (
    set "MODE=debug"
    shift
)

if /i "%~1"=="--no-build" (
    set "SKIP_BUILD=1"
) else (
    set "SKIP_BUILD=0"
)

call :require_tool "%CMAKE_BIN%" || exit /b 1
call :require_tool "%OPENOCD_BIN%" || exit /b 1

if "%SKIP_BUILD%"=="0" (
    %CMAKE_BIN% --preset %BUILD_TYPE% || exit /b 1
    %CMAKE_BIN% --build --preset %BUILD_TYPE% || exit /b 1
)

if /i "%MODE%"=="debug" (
    call :require_tool "%GDB_BIN%" || exit /b 1

    if not exist "%ELF_PATH%" (
        echo ELF not found: %ELF_PATH%
        exit /b 1
    )

    for /f %%i in ('powershell -NoProfile -Command "$p = Start-Process -FilePath ''%OPENOCD_BIN%'' -ArgumentList ''-f %OPENOCD_INTERFACE_CFG% -f %OPENOCD_TARGET_CFG%'' -WindowStyle Hidden -PassThru; $p.Id"') do set "OPENOCD_PID=%%i"
    if "%OPENOCD_PID%"=="" (
        echo Failed to start OpenOCD.
        exit /b 1
    )

    powershell -NoProfile -Command "$deadline=(Get-Date).AddSeconds(20); while((Get-Date) -lt $deadline){ try{ $c=New-Object Net.Sockets.TcpClient('127.0.0.1',3333); $c.Close(); exit 0 } catch { Start-Sleep -Milliseconds 200 } }; exit 1" || (
        echo Timed out waiting for OpenOCD GDB port.
        taskkill /PID %OPENOCD_PID% /T /F >nul 2>nul
        exit /b 1
    )

    %GDB_BIN% "%ELF_PATH%" -ex "target extended-remote :3333" -ex "monitor reset halt" -ex "load" -ex "break main" -ex "continue"

    taskkill /PID %OPENOCD_PID% /T /F >nul 2>nul
) else (
    %OPENOCD_BIN% -f %OPENOCD_INTERFACE_CFG% -f %OPENOCD_TARGET_CFG% -c "init; reset run; shutdown" || exit /b 1
    echo Target is running.
)

exit /b 0

:require_tool
where %~1 >nul 2>nul
if errorlevel 1 (
    echo Missing required tool: %~1
    exit /b 1
)
exit /b 0
