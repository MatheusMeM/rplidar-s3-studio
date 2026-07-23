# Plano de Implementação — Visualizador Estético RPLIDAR S3

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Bridge Python (serial → WebSocket, com gravação/replay/simulador) + renderer WebGL2 (persistência, dithering, 4 presets, export 9:16 e 4:5) conforme `PRD_visualizador_lidar_s3.md` v1.1.

**Architecture:** Dois processos desacoplados: `bridge/` (aquisição, decodificação do protocolo Slamtec, WS server, JSONL record/replay, simulador sintético) e `viz/index.html` (renderer WebGL2 zero-build). O renderer não distingue live/replay/sim.

**Tech Stack:** Python 3.13 global (`C:\Python313\python.exe`), pyserial 3.5, websockets 16.1, pytest 9.1; HTML + WebGL2 puro.

**Notas de ambiente:** pasta não é repo git (Drive sync) — sem steps de commit; scripts Python sempre em arquivo; testes rodam com caminho absoluto do interpretador. Exports pesados nascem no scratchpad.

---

## Estrutura de arquivos

```
RPLIDAR-S3 - project/
  bridge/
    protocol.py       # construção de requests + parsing de respostas (puro, sem I/O)
    scans.py          # montagem de nós em voltas completas (revoluções)
    sim.py            # gerador sintético de varreduras (sala + figura em movimento)
    bridge.py         # CLI: --port/--sim/--replay/--record/--list-ports; serial + WS server
    test_protocol.py  # testes pytest do protocol.py
    test_scans.py     # testes pytest do scans.py
  viz/
    index.html        # renderer WebGL2 completo (single file)
  PRD_visualizador_lidar_s3.md
  PLANO_implementacao_2026-07-23.md
  docs-oficiais/LR001_...pdf
```

Interface entre bridge e viz (contrato WS, JSON, 1 msg por volta):
```json
{"t": 1721741000123, "rpm": 600.0, "pts": [[angulo_graus, dist_mm, quality], ...]}
```
`quality = -1` quando o formato não fornece (Dense 0x85). Replay/gravação usam o mesmo objeto, um por linha (JSONL).

---

### Task 1: `bridge/protocol.py` — requests e parsing Legacy (TDD)

**Files:** Create `bridge/protocol.py`, `bridge/test_protocol.py`

- [x] Testes: request STOP/RESET/SCAN/GET_INFO/GET_HEALTH sem payload (`A5 25`, `A5 40`, `A5 20`, `A5 50`, `A5 52`); EXPRESS_SCAN com payload 5 bytes + checksum XOR (`A5 82 05 <mode> 00 00 00 00 <chk>`); MOTOR_SPEED_CTRL (`A5 A8 02 <rpm_lo> <rpm_hi> <chk>`); GET_LIDAR_CONF com type u32 + payload.
- [x] Testes: parse do response descriptor `A5 5A` → (length 30 bits, send_mode 2 bits, data_type). Vetores do PDF: SCAN → len=5, mode=1, type=0x81; Dense → len=84, mode=1, type=0x85; GET_INFO → len=20, mode=0, type=0x04.
- [x] Testes: parse device info (20 bytes: model byte → MajorModel = high nibble? Não — modelo é byte único, S-series id = valor; S3 = 8*16+sub? Verificar contra SDK: model u8; S3 → 0x61+? Usar byte cru e expor `model_raw`), health (3 bytes), legacy node 5 bytes: bits S/S̄ validados, C bit, quality = byte0>>2, angle = ((b1>>1)|(b2<<7))/64.0, dist = u16(b3,b4)/4.0.
- [x] Implementação mínima que passa; rodar `C:\Python313\python.exe -m pytest bridge/test_protocol.py -v` → PASS.

### Task 2: `protocol.py` — Dense Capsule 0x85 (TDD)

- [x] Testes: capsule 84 bytes — sync nibbles (b0>>4==0xA, b1>>4==0x5), checksum XOR dos bytes 2..83 == nibbles baixos de b0/b1; start_angle_q6 15 bits + flag S bit15; 40 cabins u16 (dist mm, 0 = inválido).
- [x] Decodificação em pares de capsules (interpolação): θᵢ = θₐ + AngleDiff(θₐ,θᵦ)/40·i, AngleDiff soma 360 quando θᵦ<θₐ. Teste com θₐ=10°, θᵦ=20° → pontos a 10.0, 10.25, ... e wrap 355°→5°.
- [x] API: `DenseDecoder.feed(capsule_bytes) -> list[Node]` (mantém capsule anterior; flag S reinicia).

### Task 3: `protocol.py` — Ultra Dense Capsule 0x86 (TDD)

- [x] Estrutura: 2+4+2+2 + 32×5 = 170 bytes: sync/chk (2), time_stamp u32, dev_status u16, start_angle_sync_q6 u16, 32 cabins de 5 bytes = 2 amostras/cabin (64 pontos). Checksum XOR de time_stamp até o fim comparado aos nibbles de b0/b1.
- [x] Decodificação da amostra (porta fiel de `handler_capsules.cpp:951-1047`):
  - `qds = u16[k] | (nibble_k << 16)` (nibble baixo p/ amostra par, alto p/ ímpar)
  - `scale = qds & 3`; scale 0: q=qds>>12, d_q2=(qds&0xFFC)*2 (com média móvel se Δ≤8); scale 1: q=(qds>>13)<<1, d_q2=(qds&0x1FFC)*3+2046·4; scale 2: q=(qds>>14)<<2, d_q2=(qds&0x3FFC)*4+8187·4; scale 3: q=(qds>>15)<<3, d_q2=(qds&0x7FFC)*5+24567·4
  - ângulo interpolado como no 0x85 mas com 64 passos e aritmética q8/q16; sync bit por cruzamento de 360°.
- [x] Testes com cabins construídos artificialmente nos 4 scales + wrap de ângulo.

### Task 4: `bridge/scans.py` — montagem de voltas (TDD)

- [x] `RevolutionAssembler.add(node) -> Revolution | None`: acumula nós, fecha volta no flag S (ou salto de ângulo decrescente como fallback), calcula RPM = 60/ΔT entre fechamentos; descarta voltas com <50 pontos (lixo de partida).
- [x] Testes: 2 voltas sintéticas com S bit; fallback sem S bit; RPM ~600 com timestamps espaçados 100 ms.

### Task 5: `bridge/sim.py` — simulador

- [x] `SimSource(rate_hz=10, pts=1600)`: gera revoluções de uma sala retangular 6×4 m via ray-casting do centro, com 1 "pessoa" (blob circular r=0,25 m) orbitando + ruído gaussiano de ±15 mm e dropout de 2%. Quality sintética em função da distância. Gera dict no contrato WS.
- [x] Smoke test: 3 voltas geradas, ~1600 pts, distâncias entre 0,3 e 7 m.

### Task 6: `bridge/bridge.py` — CLI + serial + WS + record/replay

- [x] `--list-ports`: lista COM ports com descrição USB (identificar CP2102).
- [x] `--port COMx [--mode legacy|dense|auto]`: conecta 1M baud, GET_INFO + GET_HEALTH + GET_LIDAR_CONF (count, nomes, us/sample, ans_type, típico) impressos no console (Fase 0 do PRD); inicia scan (auto = modo típico via EXPRESS_SCAN; legacy = SCAN 0x20), thread de leitura → decoder → assembler → fila.
- [x] `--sim`: usa SimSource no lugar da serial.
- [x] `--replay arq.jsonl [--loop] [--speed X]`: reproduz com timing.
- [x] `--record arq.jsonl`: grava tudo que publica.
- [x] WS server em `ws://localhost:8765`, broadcast da última volta; serve `viz/` via http.server em `http://localhost:8000` (thread) para evitar restrições file://.
- [x] STOP + desligamento limpo no Ctrl+C (STOP, aguardar 10 ms, fechar serial).
- [x] Teste manual: `--sim` + wscat/cliente de teste → JSON válido a ~10 Hz.

### Task 7: `viz/index.html` — renderer WebGL2

- [x] WS client com auto-reconexão; parse do contrato; ring buffer das últimas N voltas (N=120).
- [x] Pipeline: pontos → FBO persistência (decay configurável) → composição com bloom barato (2 passes blur) + grão → dither pass (Bayer 8×8 / blue noise procedural) com paleta do preset → tela.
- [x] Presets 1-4 (teclas 1-4): Fantasma 1-bit, Fósforo (verde, persistência longa), Feitiçaria (tokens do design system), Térmico (gradiente por quality; fallback delta de movimento quando quality==-1).
- [x] Mapeamentos: dist → raio (zoom Z/X, escala no HUD), quality → intensidade, delta entre voltas → realce.
- [x] Grid polar com anéis em metros reais + HUD (modelo, RPM, pts/s, preset) tipografia mono; tecla H esconde tudo.
- [x] Aspect: tecla V alterna 9:16 / 4:5 / livre (viewport letterbox).
- [x] Painel de ajustes (decay, ganho, tamanho do ponto, densidade dither) — tecla P.

### Task 8: Export

- [x] Tecla R: MediaRecorder do canvas (WebM 1080×1920 quando em 9:16), download automático.
- [x] Tecla S: still PNG 2160×2700 (render offscreen em resolução alta do mesmo estado).

### Task 9: Validação end-to-end sem hardware

- [x] `pytest bridge/ -v` → tudo PASS.
- [x] `bridge.py --sim` + viz aberto: sala + figura orbitando visíveis nos 4 presets; gravar 10 s de JSONL; replay reproduz idêntico.
- [x] Screenshot de verificação de cada preset.

### Task 10: Fase 0 com hardware (requer S3 conectado)

- [x] `--list-ports` → CP210x na **COM8**; handshake OK (S3M1, fw 1.02, hw 18, health Good).
- [x] ANS_TYPE confirmado: típico #1 DenseBoost = **0x85** (sem qualidade); existe modo #2 UltraDense = **0x86** (com qualidade, 32k sps, 40 m) — flag `--scan-mode 2` adicionado ao CLI. Ambos os decoders validados com dados reais (~2600-3400 pts/volta).
- [x] Primeira captura real: `capturas/2026-07-23_ultradense_primeira_captura.jsonl` (140 voltas, quality 3-122 média 69,6).

## Self-review

- Cobertura do PRD: F1-F2 (Task 6), F3 (T7), F4 (T6), F5 (T7), F6-F7 (T8), F8 (T7), F9 (T7 WS/T6), F10 (T6 via MOTOR_SPEED_CTRL exposto no CLI `--rpm`); presets §5 (T7); fases 0-3 cobertas, fase 4 = Tasks 2-3 já antecipadas, fase 5 é sessão criativa fora do plano.
- Sem placeholders; tipos consistentes (Node = dataclass angle_deg/dist_mm/quality/sync; Revolution = t/rpm/pts).
