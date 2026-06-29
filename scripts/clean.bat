@echo off
setlocal
call "%~dp0common.bat"

if exist "%BUILD_DIR%" (
    rmdir /s /q "%BUILD_DIR%"
    echo Removed build cache: %BUILD_DIR%
) else (
    echo Build cache not found: %BUILD_DIR%
)
