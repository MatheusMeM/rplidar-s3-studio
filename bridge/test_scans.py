"""Testes do RevolutionAssembler."""
from protocol import Node
from scans import RevolutionAssembler


def _volta(n, t0, dt_ms, sync_first=True):
    """Gera nós de uma volta de n pontos a partir de t0."""
    nodes = []
    for i in range(n):
        nodes.append((Node(angle_deg=360.0 * i / n, dist_mm=1000.0,
                           quality=40, sync=(i == 0 and sync_first)),
                      t0 + dt_ms * i / n))
    return nodes


def test_fecha_volta_no_sync_e_mede_rpm():
    asm = RevolutionAssembler(min_pts=50)
    revs = []
    t = 0.0
    for k in range(3):
        for node, t_ms in _volta(100, k * 100.0, 100.0):
            r = asm.add(node, t_ms)
            if r:
                revs.append(r)
    # 3 voltas alimentadas -> 2 fechadas (a 3a fica no buffer)
    assert len(revs) == 2
    assert len(revs[0].pts) == 100
    assert revs[0].rpm == 0.0          # primeira volta: sem referência
    assert abs(revs[1].rpm - 600.0) < 1.0  # 100 ms/volta = 600 rpm


def test_fallback_queda_de_angulo_sem_sync():
    asm = RevolutionAssembler(min_pts=50)
    revs = []
    for k in range(2):
        for node, t_ms in _volta(80, k * 100.0, 100.0, sync_first=False):
            r = asm.add(node, t_ms)
            if r:
                revs.append(r)
    assert len(revs) == 1
    assert len(revs[0].pts) == 80


def test_descarta_volta_curta_e_pontos_invalidos():
    asm = RevolutionAssembler(min_pts=50)
    revs = []
    # volta curta (10 pts) seguida de duas voltas cheias
    for node, t_ms in _volta(10, 0.0, 10.0):
        r = asm.add(node, t_ms)
        if r:
            revs.append(r)
    for k in range(2):
        for node, t_ms in _volta(100, 100.0 + k * 100.0, 100.0):
            node.dist_mm = 0.0 if node.angle_deg < 36.0 else 1000.0
            r = asm.add(node, t_ms)
            if r:
                revs.append(r)
    assert len(revs) == 1
    assert len(revs[0].pts) == 90  # 10% dos pontos com dist=0 descartados
