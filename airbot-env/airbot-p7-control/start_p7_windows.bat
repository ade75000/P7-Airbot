@echo off
setlocal
REM Lance l'interface securisee AIRBOT P7 en mode LECTURE SEULE (aucun mouvement au demarrage)
set VENV_PY=C:\Users\mofiz\airbot-env\Scripts\python.exe
if not exist "%VENV_PY%" set VENV_PY=python

echo Demarrage de l'interface AIRBOT P7 (gRPC 192.168.25.201:50071, Lecture seule)...
start "" http://127.0.0.1:8080
"%VENV_PY%" -m backend.server --backend p7_grpc --host 192.168.25.201 --port 50071 --web-host 127.0.0.1 --web-port 8080
endlocal
