# Robotrol v2 — agents.md

**Status:** Hobby-Projekt, aktiv (Wiederaufnahme 2026-04-30)
**Kostenstelle:** ROBOTROL
**Lead-Level:** Minimal

## Zweck
6-DoF Robotik-Steuerung (Moveo, EB300, EB15_red) mit tkinter-GUI: serielle GRBL/FluidNC-Anbindung, Kinematik (DH/FK/IK), G-Code-Queue, Pick&Place-Subsystem, Chess-Vision-Pipeline.

## Module
- **Backend** (testbar, ohne tkinter): `config/`, `serial/`, `kinematics/`, `queue/`, `visualizer/`, `vision/`, `chess/`, `pickplace/`
- **GUI** (tkinter, lazy-loaded Tabs): `gui/app.py` (Koordinator), `gui/tabs/` (12 Tabs), `gui/panels/`
- **Profile:** `profiles/{Moveo,EB300,EB15_red}.json` — kalibriert, **nie ohne User-Auftrag aendern**

## Einstieg
- Start: `python -m robotrol` aus Repo-Root
- Tests: `pytest tests/ -v` (25 Tests, grün Stand 2026-04-30)
- Architektur-Details: siehe `CLAUDE.md`

## Sicherheit
Limit-Checks, Homing-Guards und Clamp-Funktionen sind safety-critical und duerfen nicht entfernt werden. Endstops nur fuer Moveo aktiv.
