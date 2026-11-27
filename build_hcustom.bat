@echo off
setlocal enabledelayedexpansion

if "%~1"=="" (
    echo Usage: build_hcustom.bat "Houdini installation directory" [output directory]
    exit /b 1
)

set "HOUDINI_ROOT=%~1"
set "OUTPUT_DIR=%~2"
if "%OUTPUT_DIR%"=="" set "OUTPUT_DIR=%~dp0dso"

if not exist "%HOUDINI_ROOT%\bin\hcustom.exe" (
    echo hcustom not found under "%HOUDINI_ROOT%".
    exit /b 1
)
if not exist "%OUTPUT_DIR%" mkdir "%OUTPUT_DIR%"

set "COMPILER_FLAGS="
set "FLAGS_FILE=%TEMP%\hcustom_flags_%RANDOM%.txt"
"%HOUDINI_ROOT%\bin\hcustom.exe" -c > "%FLAGS_FILE%"
for /f "delims=" %%F in ('findstr /C:"H_PYTHON_VERSION" "%FLAGS_FILE%"') do set "COMPILER_FLAGS=%%F"
del "%FLAGS_FILE%"
if not defined COMPILER_FLAGS (
    echo Could not read Houdini compiler flags.
    exit /b 1
)
set "PYTHON_VERSION="
set "PYTHON_FLAG=%COMPILER_FLAGS:*H_PYTHON_VERSION=%"
set "PYTHON_FLAG=%PYTHON_FLAG:~1%"
for /f "tokens=1 delims= " %%V in ("%PYTHON_FLAG%") do set "PYTHON_VERSION=%%V"
if not defined PYTHON_VERSION (
    echo Could not determine Houdini's Python version.
    exit /b 1
)
set "PYTHON_LIBS=%HOUDINI_ROOT%\python%PYTHON_VERSION:.=%\libs"
set "PYTHON_LIB=python%PYTHON_VERSION:.=%.lib"
if not exist "%PYTHON_LIBS%\%PYTHON_LIB%" set "PYTHON_LIB=python3.lib"
if not exist "%PYTHON_LIBS%\%PYTHON_LIB%" (
    echo Houdini Python import library not found under "%HOUDINI_ROOT%".
    echo Detected Python version: "%PYTHON_VERSION%"
    echo Expected library directory: "%PYTHON_LIBS%"
    exit /b 1
)

"%HOUDINI_ROOT%\bin\hcustom.exe" -L "%PYTHON_LIBS%" -l "%PYTHON_LIB%" -i "%OUTPUT_DIR%" "%~dp0LOP_SourceMerge.C"
if errorlevel 1 exit /b %errorlevel%
copy /y "%~dp0icons\LOP_objmergelop.svg" "%OUTPUT_DIR%\LOP_objmergelop.svg" >nul
if errorlevel 1 (
    echo Could not copy the operator icon to "%OUTPUT_DIR%".
    exit /b 1
)
if not exist "%OUTPUT_DIR%\config\Icons" mkdir "%OUTPUT_DIR%\config\Icons"
copy /y "%~dp0icons\LOP_objmergelop.svg" "%OUTPUT_DIR%\config\Icons\LOP_objmergelop.svg" >nul
if errorlevel 1 (
    echo Could not install the icon under "%OUTPUT_DIR%\config\Icons".
    exit /b 1
)
if not exist "%OUTPUT_DIR%\help\nodes\lop" mkdir "%OUTPUT_DIR%\help\nodes\lop"
copy /y "%~dp0help\nodes\lop\objmergelop.txt" "%OUTPUT_DIR%\help\nodes\lop\objmergelop.txt" >nul
if errorlevel 1 (
    echo Could not install the Chinese help under "%OUTPUT_DIR%\help\nodes\lop".
    exit /b %errorlevel%
)

exit /b 0
