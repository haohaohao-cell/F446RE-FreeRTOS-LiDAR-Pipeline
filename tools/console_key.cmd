@echo off
REM ---------------------------------------------------------------------------
REM Wrapper so console_key.ps1 runs even when the execution policy is Restricted.
REM
REM Usage:
REM     tools\console_key.cmd "d"
REM     tools\console_key.cmd "c:400,e:300,f:1500,e:600,x:300"
REM ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0"
set PS=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe
"%PS%" -NoProfile -ExecutionPolicy Bypass -File "console_key.ps1" %*
exit /b %ERRORLEVEL%
