@echo off
setlocal

set "PROJECT_DIR=%~dp0"
set "KEIL_DIR=%PROJECT_DIR%MDK-ARM"

if not exist "%KEIL_DIR%" (
    echo Keil directory not found: "%KEIL_DIR%"
    exit /b 1
)

for /r "%KEIL_DIR%" %%F in (
    *.lst
    *.lnp
    *.obj
    *.omf
    *.rpt
    *.__i
    *.crf
    *.o
    *.d
    *.axf
    *.tra
    *.dep
    *.iex
    *.map
    *.plg
    *.hex
    *.bin
    *.sct
) do del /f /q "%%~fF" >nul 2>&1

for /r "%KEIL_DIR%\CtrlBoard-H7_WS1812" %%F in (*.htm) do del /f /q "%%~fF" >nul 2>&1

echo Keil build files cleaned.
endlocal
exit /b 0
