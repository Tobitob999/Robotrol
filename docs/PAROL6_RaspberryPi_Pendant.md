# PAROL6 – Standalone-Steuerung auf Raspberry Pi 4 (7"-Display)

Anleitung und Standsprotokoll für die Übergabe an die Umsetzung unter Linux.
Erstellt: 2026-12-17 (Windows-Session). Lesen vor dem ersten Code-Commit auf dem Pi.

---

## 0. Ziel

- Der Pi 4 steuert den PAROL6 eigenständig, ohne PC: Status, Homing, Jog per Gamepad (Gelenk + Fixed TCP), Punkte teachen, Programme ausführen.
- Bedienung über das 7"-Touch-Display (800×480) und das Gamepad, ohne Maus und Tastatur.
- Raspberry Pi OS **Lite**, also ohne Desktop-Umgebung. Die App läuft als Kiosk direkt auf einem minimalen X-Server (siehe 3.1).
- Nicht auf dem Pi: Chess-Vision, Pick&Place/TNT, der 3D-Visualizer (robosim), der EXE-Build und der FluidNC-OTA-Updater.

---

## 1. Stand am 2026-12-17

### 1.1 Roboter (PAROL6)
- Eigenbau eines Source Robotics PAROL6 mit eigenem Robo-Board in EB15-Board-Konfiguration (ESP32, **FluidNC v4.0.3**; v4.1.1 wurde wegen eines Homing-Bugs zurückgestuft).
- FluidNC-Config: `fluidnc_files/config_PAROL6.yml`, Backups daneben mit Datum.
- Achsfolge von unten: **A X Y B Z C** (A=J1 Basis, X=J2, Y=J3, B=J4 Unterarmrolle, Z=J5 Handgelenk, C=J6).
- Profil: `profiles/PAROL6.json` mit DH, Limits und Werkzeug (pneumatischer Greifer „Vertical“, tool xyz 55/0/1.2 mm, rpy 0/90/0).
- FK-Referenz bei MPos=0 (L-Pose): Greiferspitze TCP=(263.77, 0, 279), Flansch (262.57, 0, 334).
- Homing: `$H` fährt X Y A B C gemeinsam (C zieht auf Pos 0 ab), danach Z. Die Homing-mpos wurden am 2026-12-16 nachgemessen; die Kontrolle am Roboter steht noch aus.
- Singularität: Bei B=0 und Z≈0 (Handgelenk) springt B. Fixed-TCP-Tests deshalb mit Z ≈ 20° beginnen.
- Achtung Boot-Loop: GPIO12 (C-Sensor) ist ein ESP32-Strapping-Pin. Ein Reset bei ausgelöstem C-Sensor führt zu `boot:0x37`. Vor dem Flashen den C-Sensor abstecken.

### 1.2 Software (Robotrol v2, Windows)
- Die Funktionen laufen unter Windows. Folgende Stände sind noch **nicht am Roboter bestätigt**: LIN-Streaming ohne Ruckeln (12-15e), Fixed-TCP-Pendel-Fix (12-16b), Tool-Achse/Tilt/Yaw (12-17a–c), RB-Langsamfahrt (12-17d).
- Bewegungslogik: Wichtige Teile liegen in **gui/**, nicht im Backend:
  - `robotrol/gui/tabs/kinematics.py`: `move_tcp_pose(linear=True)`, `step_tcp_pose`, `jog_tool_axis`
  - `robotrol/gui/tabs/fixed_tcp.py`: Fixed-TCP-Modus inklusive Gamepad
  - `robotrol/gui/gamepad_block_v3.py` und `gamepad_input.py`: Gamepad (SDL-Controller-API über pygame)
  - `robotrol/gui/tabs/programming.py` und `program.py`, `robotrol/program/` (Compiler, Feed-Override)
  - `robotrol/gui/speed.py`: gemeinsamer Tempo-Regler
- Backend: `robotrol/serial/` (pyserial, `list_ports` ist plattformneutral), `robotrol/queue/gcode_queue.py` (ACK-Streaming), `robotrol/kinematics/` (inklusive `linear.py`) und `robotrol/config/limits.py`.
- Windows-spezifisch, aber unkritisch: die DPI-Funktion in `__main__.py` ist für Nicht-Windows abgesichert. `gamepad_input.py` setzt Windows-SDL-Hints, die unter Linux wirkungslos sind (es probiert dort 3× dasselbe Backend). `simulation_pose.py` sucht eine `.exe` für den Visualizer.
- Python-Abhängigkeiten für den Pendant: numpy, pyserial, pygame, tkinter. Nicht nötig: opencv, matplotlib, PIL, chess, requests, psutil (die Tabs, die sie brauchen, werden lazy geladen; ein Fehler dabei wird nur geloggt).

### 1.3 ⚠️ Code-Stand ist nicht in Git
Der aktuelle PAROL6-Stand liegt **nicht committet** im Arbeitsverzeichnis auf dem NAS (`Z:\Projekte\robotrol_v2` = `/mnt/NAS5/Projekte/robotrol_v2`). Ungetrackt sind unter anderem `profiles/PAROL6.json`, `fluidnc_files/`, `robotrol/program/`, `robotrol/kinematics/linear.py`, `robotrol/config/limits.py`, `robotrol/gui/gamepad_input.py`, `gamepad_block_v3.py`, `speed.py`, `tabs/program*.py` und mehrere Tests. Ein `git clone` von GitHub reicht deshalb **nicht**.
Der Besitzer entscheidet, welchen Weg er nimmt:
- **(a)** Vor dem Start auf Windows committen und pushen, dann auf dem Pi klonen. Empfohlen, weil die Arbeit dann sauber auf einem Branch `pi-pendant` läuft.
- **(b)** Das NAS auf dem Pi mounten und eine Arbeitskopie davon nehmen, nicht direkt auf dem NAS arbeiten, weil Windows parallel daran arbeitet.

Achtung Zeilenenden: `.gitattributes` normalisiert auf LF, und viele Dateien haben unter Windows CRLF. Das ist kein inhaltlicher Diff.

---

## 2. Teil A – Pi aufsetzen (macht der Besitzer)

1. **Raspberry Pi Imager** → Raspberry Pi OS **Lite (64-bit)**, Bookworm. In den Imager-Einstellungen Hostname `parol-pendant`, User, Passwort, SSH an und gegebenenfalls WLAN eintragen.
2. **Display**
   - Offizielles 7"-DSI-Display: funktioniert ohne weitere Einstellungen, Touch über libinput. Bei Bedarf drehen mit `display_lcd_rotate`/`dtoverlay` in `/boot/firmware/config.txt`.
   - HDMI-7"-Display: Auflösung 800×480 gegebenenfalls in `config.txt` (`hdmi_cvt`) eintragen und den Touch-Treiber laut Hersteller einrichten.
3. **Pakete**
   ```bash
   sudo apt update && sudo apt full-upgrade -y
   sudo apt install -y git python3-venv python3-tk python3-numpy python3-serial python3-pygame \
       xserver-xorg xinit x11-xserver-utils xserver-xorg-input-libinput unclutter
   sudo usermod -aG dialout,input $USER     # serielle Ports + Gamepad; danach neu einloggen
   ```
4. **Code holen**, je nach Weg aus 1.3 per `git clone` (Branch) oder als Kopie vom NAS (`cifs-utils`, Mount nach `/mnt/NAS5`).
5. **Claude Code** installieren (`curl -fsSL https://claude.ai/install.sh | bash`), im Repo starten und auf diese Datei verweisen.
6. **Hardware**: Netzteil 5V/3A original (Unterspannung führt zu Resets im Betrieb), Kühlkörper oder Lüfter am Pi. Board und Gamepad per USB anstecken und mit `ls /dev/ttyUSB* /dev/ttyACM*` und `ls /dev/input/js*` prüfen.
7. **Not-Aus** als Hardware im Motor- bzw. Board-Kreis. Ein Software-Stop auf dem Touchscreen ist **kein** Not-Aus.

---

## 3. Teil B – Arbeitsauftrag für die Umsetzung (Linux-Kollege)

### 3.1 Architektur-Entscheidung
- **Minimaler X-Server ohne Desktop + tkinter im Vollbild.** Begründung: Die Bewegungslogik (Fixed TCP, Gamepad, step_tcp_pose, Programming) steckt in tkinter-Klassen unter `gui/`. Eine Neuentwicklung (z. B. pygame/kmsdrm) müsste sicherheitskritische Logik doppeln.
- Der Pendant ist eine **eigene Oberfläche auf denselben Objekten**: `python -m robotrol --pendant` baut `RobotrolApp` mit einem schlanken Layout (800×480, Vollbild, große Touch-Buttons ≥ 48 px). Die benötigten Tabs (kinematics, fixed_tcp, gamepad, programming) werden instanziert, aber nicht im Notebook angezeigt bzw. nur intern genutzt.
- Wenn Logik für den Pendant aus einem Tab gelöst werden muss, kommt sie ins Backend (ohne tkinter, Regel 4 in CLAUDE.md) und bekommt einen Test. Die Windows-App muss danach unverändert laufen.

### 3.2 Schritte mit Abnahmekriterien
1. **Lauffähigkeit**: venv mit `--system-site-packages`, dann `pytest tests/ -v` grün auf dem Pi. Die normale GUI startet (`startx` → `python -m robotrol`), Verbindung zu `/dev/ttyUSB0` bzw. `ttyACM0` mit 115200, Status-Poll und MPos laufen.
2. **FK-Check** für PAROL6 bei MPos=0: TCP=(263.77, 0, 279). Zusätzlich EB300 und Moveo laut CLAUDE.md.
3. **Gamepad unter Linux**: `gamepad_input.py` um einen Linux-Zweig ergänzen (ein einziger SDL-Durchlauf, keine Windows-Hints). Die Hang-Probe (Subprozess) bleibt. Mapping prüfen: Sticks, LT/RT, LB/RB und das D-Pad liefern dieselben Werte wie unter Windows.
4. **Pendant-Layout** `--pendant` mit folgenden Screens: Status/DRO (MPos, TCP, Alarm, Verbindung) · Homing ($H, $X, Endstop-Anzeige) · Jog (Gelenk und Fixed TCP, Tempo-Regler, Langsamfahrt) · Programm (Punkt teachen, Liste, Run/Step/Stop, Override) · Setup (Port, Profil fest PAROL6, Gamepad-Status). Den Stop-Button immer sichtbar halten.
5. **Kiosk**: Autologin auf tty1 und `startx` aus `.bash_profile`. `.xinitrc` mit `xset s off -dpms s noblank`, `unclutter -idle 0.5 &` und `exec .venv/bin/python -m robotrol --pendant`. Bei einem Absturz startet die App neu, ohne den Roboter zu bewegen.
6. **Roboter-Abnahme** (mit dem Besitzer): Homing, Gelenk-Jog aller 6 Achsen, Fixed TCP (Start Z≈20°), Punkte teachen und abfahren, Stop während einer LIN-Bahn, Gamepad abziehen während der Fahrt.

### 3.3 Regeln (nicht verhandelbar)
- `profiles/*.json` und `fluidnc_files/*.yml` **nie** ohne ausdrückliche Freigabe des Besitzers ändern.
- Limit-Checks, Clamps, Homing-Guards, „TCP step blocked“, die Sprunggrenze von 10° und die Vorlaufgrenze bleiben unverändert.
- Bewegungen laufen nur über `GCodeQueue.stream()` bzw. die bestehenden Methoden. Nie mehrere Zeilen per `send_line` fluten. Kartesische Bahnen mit `linear=True` fahren.
- Totmann-Prinzip am Gamepad: Jog nur, solange der Stick bzw. die Taste gehalten wird. Bei Gamepad-Verlust oder App-Fokusverlust Feed-Hold `!` senden.
- Kein nacktes `except:`. UI-Texte auf Englisch. Tests mit `pytest tests/ -v`.
- Nach einem abgebrochenen Homing **nicht** per EN resetten, solange der C-Sensor ausgelöst sein kann (Boot-Loop, siehe 1.1).

### 3.4 Bekannte Fallen
- `pygame.init()` startet auch das Display-Subsystem. Im Kiosk ist X vorhanden. Wer ohne X testet (per SSH), setzt `SDL_VIDEODRIVER=dummy`.
- Die Achsnummern des Gamepads hängen vom Treiber ab. Nur die SDL-GameController-API nutzen, keine Raw-Achsen.
- Die tkinter-Skalierung auf dem kleinen Display über `tk scaling` bzw. feste Pixelgrößen einstellen und an echter Hardware prüfen.
- `simulation_pose.py` und der Visualizer-Tab nicht laden (`.exe`-Pfad).

---

## 4. Offene Punkte (vom Besitzer zu klären)
- [ ] Code-Übergabe: Weg (a) Commit und Push oder (b) Kopie vom NAS?
- [ ] Display-Typ: offizielles DSI oder HDMI? RAM-Größe des Pi?
- [ ] Gamepad-Modell (Xbox, 8BitDo, …) und Anschluss per USB oder Bluetooth? USB wird für Sicherheit und Latenz empfohlen.
- [ ] Ist der Hardware-Not-Aus vorhanden bzw. verdrahtet?
- [ ] Sollen Programme mit dem PC getauscht werden (`data/programs/`, Sync über NAS)?

---

## 5. Standsprotokoll (laufend fortschreiben, neueste Zeile unten)

| Datum | Wer | Stand / Ergebnis | Nächster Schritt |
|-------|-----|------------------|------------------|
| 2026-12-17 | Claude (Windows) | Protokoll erstellt, Code-Stand analysiert, Architektur festgelegt (X-Kiosk + tkinter-Pendant) | Besitzer: Pi aufsetzen (Teil A), offene Punkte klären |
| 2026-12-18 | Claude (Windows) | Weg (a) erledigt: Stand auf Branch `pi-pendant` gepusht (a404212), 168 Tests grün. Auf dem Pi: `git clone -b pi-pendant https://github.com/Tobitob999/Robotrol.git` | Linux-Claude: Teil B, Schritt 1 |
| | | | |
