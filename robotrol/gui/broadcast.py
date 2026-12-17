"""
Robotrol v7.5 — BroadcastManager.

Broadcasts send_line / send_ctrl_x to a primary SerialClient and up to
N_SECONDARY secondary SerialClients (R2-R4).  Only the primary has GUI
listeners wired — secondary responses are silently discarded.

Attribute reads fall through to the primary so capability flags
(supports_endstops, is_fluidnc, ...) and connect/disconnect calls work
unchanged through the existing toolbar code.
"""
from __future__ import annotations

import logging
from typing import List, Optional

from robotrol.serial.client import SerialClient

logger = logging.getLogger(__name__)

N_SECONDARY = 3  # slots for R2, R3, R4


class BroadcastManager:
    """Broadcast layer: one primary + up to N_SECONDARY secondary SerialClients.

    send_line / send_ctrl_x go to every connected robot.
    All other attribute reads delegate to the primary.
    """

    def __init__(self, primary: SerialClient) -> None:
        self._primary = primary
        self._secondaries: List[Optional[SerialClient]] = [None] * N_SECONDARY

    # ── Broadcast ─────────────────────────────────────────────────────────────

    def send_line(self, cmd: str) -> None:
        self._primary.send_line(cmd)
        for i, sc in enumerate(self._secondaries):
            if sc is None:
                continue
            if sc.ser is None:
                logger.warning("[Broadcast] R%d: ser=None, skipping '%s'", i + 2, cmd)
                continue
            try:
                sc.send_line(cmd)
                logger.info("[Broadcast] R%d -> %s", i + 2, cmd)
            except Exception as exc:
                logger.warning("[Broadcast] R%d send failed: %s", i + 2, exc)

    def send_realtime(self, data: bytes) -> None:
        self._primary.send_realtime(data)
        for sc in self._secondaries:
            if sc is not None and sc.ser is not None:
                sc.send_realtime(data)

    def send_ctrl_x(self) -> None:
        self._primary.send_ctrl_x()
        for sc in self._secondaries:
            if sc is not None and sc.ser is not None:
                try:
                    sc.send_ctrl_x()
                except Exception as exc:
                    logger.debug("Secondary send_ctrl_x failed: %s", exc)

    # ── Secondary management ──────────────────────────────────────────────────

    def get_secondary(self, slot: int) -> SerialClient:
        """Return secondary SerialClient for *slot* (0-based = R2/R3/R4), creating on demand."""
        if self._secondaries[slot] is None:
            self._secondaries[slot] = SerialClient()
        return self._secondaries[slot]  # type: ignore[return-value]

    def connect_secondary(self, slot: int, port: str, backend: str = "fluidnc") -> None:
        sc = self.get_secondary(slot)
        sc.set_backend(backend)
        sc.connect(port)
        logger.warning("[Broadcast] R%d CONNECTED on %s [%s] ser=%s",
                       slot + 2, port, backend, sc.ser)

    def disconnect_secondary(self, slot: int) -> None:
        sc = self._secondaries[slot]
        if sc is not None:
            try:
                sc.disconnect()
            except Exception as exc:
                logger.debug("Secondary R%d disconnect: %s", slot + 2, exc)

    def disconnect_all_secondaries(self) -> None:
        for i in range(N_SECONDARY):
            self.disconnect_secondary(i)

    def connected_mask(self) -> List[bool]:
        """Return a list of booleans indicating which secondaries are connected."""
        return [
            (sc is not None and sc.ser is not None)
            for sc in self._secondaries
        ]

    # ── Attribute pass-through to primary ────────────────────────────────────

    def __getattr__(self, name: str):
        return getattr(self._primary, name)
