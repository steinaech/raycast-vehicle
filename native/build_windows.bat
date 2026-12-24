@echo off
rem Builds bin\engine_sound.windows.x86_64.dll with Visual Studio's C++ tools. Stop a running
rem game first: it keeps the old file open. Restart the editor afterwards to load the new one.
setlocal
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VS=%%i"
if not defined VS echo Visual Studio with the C++ tools was not found.& exit /b 1
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul 2>nul
if not exist "%~dp0..\bin" mkdir "%~dp0..\bin"
set "OBJECTS=%TEMP%\raycast_vehicle_engine_sound"
if not exist "%OBJECTS%" mkdir "%OBJECTS%"
cl /nologo /LD /O2 /W3 /std:c++17 /EHsc /utf-8 /MT "%~dp0engine_sound_extension.cpp" /Fo"%OBJECTS%\\" /Fe"%OBJECTS%\engine_sound.windows.x86_64.dll" || exit /b 1
copy /y "%OBJECTS%\engine_sound.windows.x86_64.dll" "%~dp0..\bin\" >nul || exit /b 1
echo Built bin\engine_sound.windows.x86_64.dll
