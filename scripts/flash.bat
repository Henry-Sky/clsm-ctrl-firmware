@echo off
setlocal
call "%~dp0common.bat"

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

if not exist "%ELF_PATH%" (
    echo ELF not found: %ELF_PATH%
    exit /b 1
)

%OPENOCD_BIN% -f %OPENOCD_INTERFACE_CFG% -f %OPENOCD_TARGET_CFG% -c "program %ELF_PATH% verify reset exit" || exit /b 1
echo Flash done: %ELF_PATH%
exit /b 0

:require_tool
where %~1 >nul 2>nul
if errorlevel 1 (
    echo Missing required tool: %~1
    exit /b 1
)
exit /b 0
