"""Montagem de nós individuais em voltas completas (revoluções)."""
from __future__ import annotations

from dataclasses import dataclass, field

from protocol import Node


@dataclass
class Revolution:
    t: float            # epoch ms do fechamento da volta
    rpm: float          # 0.0 quando ainda não medível
    pts: list[list]     # [[angle_deg, dist_mm, quality], ...]

    def to_dict(self) -> dict:
        return {"t": round(self.t, 1), "rpm": round(self.rpm, 1),
                "pts": self.pts}


@dataclass
class RevolutionAssembler:
    """Acumula nós e fecha a volta no flag de sync (ou queda de ângulo
    como fallback). Voltas com menos de `min_pts` pontos são descartadas
    (lixo do arranque do motor)."""
    min_pts: int = 50
    _buf: list[list] = field(default_factory=list)
    _last_angle: float | None = None
    _last_close_t: float | None = None

    def add(self, node: Node, t_ms: float) -> Revolution | None:
        wrapped = (self._last_angle is not None
                   and node.angle_deg < self._last_angle - 180.0)
        rev: Revolution | None = None
        if (node.sync or wrapped) and self._buf:
            if len(self._buf) >= self.min_pts:
                rpm = 0.0
                if self._last_close_t is not None and t_ms > self._last_close_t:
                    rpm = 60000.0 / (t_ms - self._last_close_t)
                rev = Revolution(t=t_ms, rpm=rpm, pts=self._buf)
            self._buf = []
            self._last_close_t = t_ms
        if node.dist_mm > 0:
            self._buf.append([round(node.angle_deg, 3),
                              round(node.dist_mm, 1), node.quality])
        self._last_angle = node.angle_deg
        return rev
