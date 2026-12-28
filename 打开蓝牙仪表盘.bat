@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"

set "PORT=8765"
set "URL=http://127.0.0.1:%PORT%/web/"

powershell -NoProfile -Command "try { $r = Invoke-WebRequest -Uri 'http://127.0.0.1:%PORT%/api/health' -TimeoutSec 1 -UseBasicParsing; if ($r.StatusCode -eq 200) { exit 0 } else { exit 1 } } catch { exit 1 }"
if errorlevel 1 (
  echo Starting local web server on http://127.0.0.1:%PORT%/ ...
  start "CO Monitor Local Sync" /min python "%~dp0tools\local_server.py"
  timeout /t 1 /nobreak >nul
)

start "" "%URL%"
endlocal
