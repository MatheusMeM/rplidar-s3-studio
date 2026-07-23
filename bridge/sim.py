"""Simulador de varreduras: sala retangular + figura em movimento.

Permite desenvolver e testar o visualizador sem o sensor conectado.
Gera revoluções no mesmo contrato do bridge (dict t/rpm/pts).
"""
from __future__ import annotations

import math
import random
import time


class SimSource:
    """Sala 6x4 m com o sensor no centro; uma 'pessoa' (cilindro r=0,25 m)
    orbita a 1,5 m + ruído gaussiano de 15 mm e 2% de dropout."""

    ROOM_HALF_W = 3.0   # m
    ROOM_HALF_H = 2.0   # m
    PERSON_R = 0.25     # m
    ORBIT_R = 1.5       # m
    ORBIT_W = 0.5       # rad/s

    def __init__(self, rate_hz: float = 10.0, pts: int = 1600,
                 seed: int | None = None) -> None:
        self.rate_hz = rate_hz
        self.pts = pts
        self.rng = random.Random(seed)
        self._phase = 0.0

    def _wall_dist(self, theta: float) -> float:
        dx, dy = math.cos(theta), math.sin(theta)
        t = math.inf
        if dx:
            t = min(t, self.ROOM_HALF_W / abs(dx))
        if dy:
            t = min(t, self.ROOM_HALF_H / abs(dy))
        return t

    def _person_dist(self, theta: float) -> float:
        cx = self.ORBIT_R * math.cos(self._phase)
        cy = self.ORBIT_R * math.sin(self._phase)
        dx, dy = math.cos(theta), math.sin(theta)
        # interseção raio-círculo
        b = cx * dx + cy * dy
        c = cx * cx + cy * cy - self.PERSON_R ** 2
        disc = b * b - c
        if disc < 0 or b < 0:
            return math.inf
        return b - math.sqrt(disc)

    def revolution(self, t_ms: float | None = None) -> dict:
        if t_ms is None:
            t_ms = time.time() * 1000.0
        self._phase += self.ORBIT_W / self.rate_hz
        pts = []
        for i in range(self.pts):
            if self.rng.random() < 0.02:  # dropout
                continue
            theta = 2 * math.pi * i / self.pts
            d = min(self._wall_dist(theta), self._person_dist(theta))
            d_mm = d * 1000.0 + self.rng.gauss(0.0, 15.0)
            quality = max(10, min(255, int(255 - d_mm / 40.0)))
            pts.append([round(math.degrees(theta), 3),
                        round(max(50.0, d_mm), 1), quality])
        return {"t": round(t_ms, 1), "rpm": self.rate_hz * 60.0, "pts": pts}
