@echo off
setlocal
call "%~dp0common.bat"

call :require_tool "%CMAKE_BIN%" || exit /b 1
%CMAKE_BIN% --preset %BUILD_TYPE% || exit /b 1
%CMAKE_BIN% --build --preset %BUILD_TYPE% || exit /b 1

echo Build done: %ELF_PATH%
exit /b 0

:require_tool
where %~1 >nul 2>nul
if errorlevel 1 (
    echo Missing required tool: %~1
    exit /b 1
)
exit /b 0
