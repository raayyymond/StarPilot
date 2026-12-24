@echo off
rem Recording review tool: starts the server in WSL and opens Chrome.  Double-click it, or:  review.cmd [recording folder]
rem Close this window (or press Ctrl-C) to stop the server.  Every action also works from the command line: cli.py --help (same folder).
setlocal
title Recording review server - close this window to stop
set "DISTRO=%REVIEW_DISTRO%"
if not defined DISTRO set "DISTRO=Ubuntu-24.04"
set "HERE=%~dp0"
call set "HERE=%%HERE:\\wsl.localhost\%DISTRO%=%%"
call set "HERE=%%HERE:\\wsl$\%DISTRO%=%%"
set "HERE=%HERE:\=/%"
rem started from a copy outside WSL: REVIEW_TOOL_DIR says where the tool is
if not "%HERE:~0,1%"=="/" set "HERE=%REVIEW_TOOL_DIR%"
if not defined HERE goto notool
set "FOLDER=%REVIEW_DEFAULT_FOLDER%"
if not defined FOLDER set "FOLDER=%USERPROFILE%\pod-recordings"
rem a folder given on the command line is added to the list; a trailing \ would swallow the closing quote further down
set "ADD=%~1"
:trim
if not defined ADD goto trimmed
if "%ADD:~-1%"=="\" set "ADD=%ADD:~0,-1%" & goto trim
:trimmed
set ADDARG=
if defined ADD set ADDARG="%ADD%"
set "PY=%REVIEW_PY%"
if not defined PY set "PY=%HERE%../../.venv/bin/python"
set "HASCHROME="
if exist "%ProgramFiles%\Google\Chrome\Application\chrome.exe" set HASCHROME=1
if exist "%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe" set HASCHROME=1
if exist "%LOCALAPPDATA%\Google\Chrome\Application\chrome.exe" set HASCHROME=1
if not defined HASCHROME echo Google Chrome is not installed on this PC: the page needs it for smooth video.
wsl.exe -d %DISTRO% --cd ~ -e test -x %PY%
if errorlevel 1 goto nopython
wsl.exe -d %DISTRO% --cd ~ -e env SIDEPOD_PROC=1 PYTHONDONTWRITEBYTECODE=1 "REVIEW_DEFAULT_FOLDER=%FOLDER%" "REVIEW_EXPORT_DIR=%USERPROFILE%\Videos\pod-review" %PY% "%HERE%cli.py" gui %ADDARG%
if errorlevel 1 pause
exit /b
:nopython
echo The tool cannot start: %PY% was not found in WSL (%DISTRO%).
echo Set REVIEW_PY to the WSL Python that has the packages of the repository.
pause
exit /b 1
:notool
echo This copy of review.cmd is outside WSL: set REVIEW_TOOL_DIR to the WSL path of tools/sidepod_review/.
pause
exit /b 1
