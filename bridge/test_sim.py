"""Smoke test do simulador."""
from sim import SimSource


def test_sim_gera_revolucoes_plausiveis():
    src = SimSource(rate_hz=10, pts=1600, seed=42)
    for _ in range(3):
        rev = src.revolution(t_ms=1000.0)
        assert rev["rpm"] == 600.0
        # ~2% dropout
        assert 1500 <= len(rev["pts"]) <= 1600
        for ang, dist, q in rev["pts"]:
            assert 0.0 <= ang < 360.0
            assert 200.0 <= dist <= 4000.0  # sala 6x4: max diag ~3.6 m
            assert 10 <= q <= 255
