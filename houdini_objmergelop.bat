@echo off
setlocal

set "PLUGIN_VERSION=%~1"
if not defined PLUGIN_VERSION set "PLUGIN_VERSION=21"

if /I "%PLUGIN_VERSION%"=="21" (
    set "HOUDINI_EXE=C:\Program Files\Side Effects Software\Houdini 21.0.792\bin\houdini.exe"
) else if /I "%PLUGIN_VERSION%"=="22" (
    set "HOUDINI_EXE=C:\Program Files\Side Effects Software\Houdini 22.0.459\bin\houdini.exe"
) else (
    echo Usage: %~nx0 [21^|22]
    exit /b 1
)

set "PLUGIN_ROOT=%~dp0dso\%PLUGIN_VERSION%.0"
set "HOUDINI_DSO_PATH=%PLUGIN_ROOT%;%HOUDINI_DSO_PATH%"
set "HOUDINI_PATH=%PLUGIN_ROOT%;%HOUDINI_PATH%"

rem Clear Houdini's cached generated dialog scripts for this operator so the
rem Source / Primitives widgets always reflect the current DLL (a stale cache
rem otherwise renders the old plain-text Source field without a picker).
if /I "%PLUGIN_VERSION%"=="21" (
    set "DIALOG_CACHE_DIR=%USERPROFILE%\Documents\houdini21.0\config\Dialogs"
) else (
    set "DIALOG_CACHE_DIR=%USERPROFILE%\Documents\houdini22.0\config\Dialogs"
)
for /r "%DIALOG_CACHE_DIR%" %%F in (objmergelop objmergelop.3) do (
    if exist "%%F" del /q "%%F" >nul 2>nul
)

start "Houdini Object Merge LOP" "%HOUDINI_EXE%"
