@echo off

set "ROOT_DIR=%~dp0.."
set "PROJECT_NAME=clsm-ctrl-firmware"
if "%BUILD_TYPE%"=="" set "BUILD_TYPE=Debug"
set "BUILD_DIR=%ROOT_DIR%\build\%BUILD_TYPE%"
set "ELF_PATH=%BUILD_DIR%\%PROJECT_NAME%.elf"
if "%OPENOCD_INTERFACE_CFG%"=="" set "OPENOCD_INTERFACE_CFG=interface/cmsis-dap.cfg"
if "%OPENOCD_TARGET_CFG%"=="" set "OPENOCD_TARGET_CFG=target/stm32f4x.cfg"
if "%OPENOCD_BIN%"=="" set "OPENOCD_BIN=openocd"
if "%CMAKE_BIN%"=="" set "CMAKE_BIN=cmake"
if "%GDB_BIN%"=="" set "GDB_BIN=arm-none-eabi-gdb"
