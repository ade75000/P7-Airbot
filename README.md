# AIRBOT P7 — Interface de contrôle sécurisée

Interface web 7 axes pour le bras **AIRBOT P7** (`arm-p7-sdk` 1.2.8, gRPC/DDS) avec simulateur local, asservissement en couple et vitesse, pince (EEF), mode PTP planifié et démarrage systématiquement **verrouillé en lecture seule** (`control_armed: false`).

## Contenu du dépôt

- `backend/` — Serveur Starlette/Uvicorn, superviseur de sécurité 50 Hz, pilotes `arm-p7-sdk` (gRPC/DDS) et simulateur 7 axes.
- `frontend/` — Interface web en français (vue 3D, profils de sécurité, Servo, PTP, Jog vitesse, compensation de gravité, pince, arrêt d'urgence).
- `tests/` — Tests automatisés de sécurité, API HTTP/WebSocket, pince et mode PTP.
- `start_p7_windows.bat` — Lanceur Windows connecté au P7 en lecture seule (`192.168.25.201:50071`).
- `lire_etat.py` — Script utilitaire en lecture seule pour afficher l'état du service et des 7 axes.
- `reset_idle.py` — Script utilitaire pour remettre le contrôleur du P7 en `IDLE` (sans mouvement).

## Installation (Python 3.12 + pip)

### Windows (PowerShell)

```powershell
# 1. Créer et activer un environnement virtuel
python -m venv C:\Users\mofiz\airbot-env
C:\Users\mofiz\airbot-env\Scripts\Activate.ps1

# 2. Installer les dépendances de l'interface
pip install -r requirements.txt

# 3. Installer le SDK officiel AIRBOT P7 (1.2.8)
pip install https://docs.discover-robotics.com/document/assets/airbot-p7/1.2.8/arm_p7_sdk-1.2.8-py3-none-any.whl
```

### Linux / macOS

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
pip install https://docs.discover-robotics.com/document/assets/airbot-p7/1.2.8/arm_p7_sdk-1.2.8-py3-none-any.whl
```

## Lancement

- **Vrai AIRBOT P7 sur Windows (lecture seule au démarrage) :** double-cliquez sur `start_p7_windows.bat` ou lancez :
  ```powershell
  python -m backend.server --backend p7_grpc --host 192.168.25.201 --port 50071 --web-host 127.0.0.1 --web-port 8080
  ```
- **Simulateur local (sans bras physique) :**
  ```powershell
  python -m backend.server --backend simulation --web-host 127.0.0.1 --web-port 8080
  ```
- Ouvrez ensuite `http://127.0.0.1:8080`. L'interface démarre toujours verrouillée (`control_armed: false`) : aucun ordre de mouvement n'est envoyé tant que vous ne cliquez pas sur **Activer le pilotage**.

## Scripts utilitaires

```powershell
# Vérifier l'état du P7 en lecture seule
python lire_etat.py

# Remettre le P7 en IDLE sans mouvement
python reset_idle.py
```
