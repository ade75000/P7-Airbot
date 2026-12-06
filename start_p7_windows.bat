@echo off
setlocal
REM Toujours se placer dans le dossier de ce script pour charger le bon module backend
cd /d "%~dp0"
REM Lance l'interface securisee AIRBOT P7 en mode LECTURE SEULE (verrouillee, control_armed=false)
set VENV_PY=C:\Users\mofiz\airbot-env\Scripts\python.exe
if not exist "%VENV_PY%" set VENV_PY=python

REM Refuse de demarrer si une ancienne instance ecoute deja sur le port 8080
netstat -ano | findstr ":8080 " | findstr "LISTENING" >nul 2>&1
if not errorlevel 1 (
    echo [SECURITE] Un serveur ecoute deja sur le port 8080.
    echo Fermez l'ancienne instance avant de relancer start_p7_windows.bat.
    pause
    exit /b 1
)

echo Demarrage de l'interface AIRBOT P7 depuis "%~dp0" (gRPC 192.168.25.201:50071, Lecture seule)...
start "" cmd /c "timeout /t 2 /nobreak >nul & start \"\" http://127.0.0.1:8080"
"%VENV_PY%" -u -m backend.server --backend p7_grpc --host 192.168.25.201 --port 50071 --web-host 127.0.0.1 --web-port 8080
endlocal
