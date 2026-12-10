@echo off
setlocal

where uv.exe >nul 2>&1
if not errorlevel 1 goto uv_path
if not exist "%USERPROFILE%\.local\bin\uv.exe" goto python_launcher
"%USERPROFILE%\.local\bin\uv.exe" run --offline --no-project python "%~dp0station.py" --reuse %*
goto done

:uv_path
uv.exe run --offline --no-project python "%~dp0station.py" --reuse %*
goto done

:python_launcher
py.exe -3 "%~dp0station.py" --reuse %*

:done
set "station_exit=%errorlevel%"
if not "%station_exit%"=="0" pause
exit /b %station_exit%
