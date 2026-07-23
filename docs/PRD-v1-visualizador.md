# PRD — Visualizador Estético RPLIDAR S3 ("Feitiçaria Industrial: LIDAR Study")

**Versão:** 1.1 — 2026-07-23 (conferida contra o protocolo oficial S-series LR001 v1.0)
**Autor:** Matheus / Feitiçaria Industrial (com Claude)
**Status:** Draft para revisão

---

## 1. Visão

Transformar o data out bruto do RPLIDAR S3 em uma peça visual de estudo — um visualizador em tempo real que trata a varredura 2D do sensor como matéria-prima estética (dithering, persistência de fósforo, feedback, grão) e produz conteúdo pronto para Instagram (Reels 9:16 + stills 4:5). Não é ferramenta de engenharia: é experimento visual publicável, com rigor técnico de aquisição por baixo.

**Uma frase:** o radar industrial vira arte generativa orientada a dados reais.

## 2. Contexto técnico

### 2.1 Sensor — RPLIDAR S3 (specs oficiais Slamtec)

| Parâmetro | Valor |
|---|---|
| Alcance | 0,05 – 40 m (70% refletividade); ~15 m (10% refletividade) |
| Taxa de amostragem | 32.000 amostras/s (modo DenseBoost) |
| Frequência de varredura | 10 Hz típico (10–20 Hz) |
| Resolução angular | 0,1125° típico (0,1125°–0,225°) → ~3.200 pontos/volta a 10 Hz |
| Resolução de distância | 10 mm |
| Acurácia | ±30 mm |
| Interface | TTL UART, **baudrate 1.000.000** (confirmado no SDK: model ID 8 → 1M) |
| Laser | Classe 1 (infravermelho, dToF) |
| Resistência à luz ambiente | 80.000 lux |
| Dimensões / massa | 55,6 × 55,6 × 41,3 mm / 115 g |
| Controle de motor | Comando `MOTOR_SPEED_CTRL` (0xA5 0xA8, payload u16 RPM); RPM=0 → idle. Velocidade 10–20 Hz ajustável: menos RPM = mais pontos/volta (0,1125°), mais RPM = refresh mais rápido (0,225°) |

Fontes: [slamtec.com/en/s3](https://www.slamtec.com/en/s3), [spec page](https://www.slamtec.com/en/s3/spec), **protocolo oficial S-series** `LR001_SLAMTEC_rplidar_S series_protocol_v1.0_en.pdf` (rev. 2023-07-24 inclui S3), [página de suporte S3](https://www.slamtec.com/en/support#rplidar-s3).

### 2.2 Protocolo de comunicação (LR001 v1.0, conferido) + SDK (`rplidar_sdk-master`, v2.1.0, C++)

**Protocolo base (oficial):** binário little-endian; request = `0xA5 + cmd [+ size + payload + checksum XOR]`. Comandos: STOP `0x25` (aguardar ≥10 ms), RESET `0x40` (aguardar ≥500 ms), SCAN `0x20`, EXPRESS_SCAN `0x82` (payload 5 bytes: working_mode + 4 reservados), GET_INFO `0x50`, GET_HEALTH `0x52`, GET_SAMPLERATE `0x59`, GET_LIDAR_CONF `0x84`, MOTOR_SPEED_CTRL `0xA8`. Toda resposta começa com descriptor `0xA5 0x5A` (length 30 bits + send mode 2 bits + data type 1 byte). Workflow recomendado: GET_HEALTH antes de SCAN; se Protection Stop, RESET.

**Modo Legacy (SCAN 0x20):** resposta de 5 bytes/amostra no fio: `quality` (u8, com bits S/S̄ de sync de volta e bit C de check), `angle_q6` (graus = q6/64), `distance_q2` (mm = q2/4). Tem qualidade, mas taxa de amostragem reduzida ("devices with ≥4 kHz lower the sampling rate in this mode").

**Modo DenseBoost (EXPRESS_SCAN 0x82):** o formato da resposta é decidido **em runtime** — o host consulta `GET_LIDAR_CONF` (entry `ANS_TYPE 0x75`) para saber qual pacote o modo típico devolve. Dois formatos relevantes:
- **Dense Capsule `0x85`** (documentado no PDF oficial): 84 bytes, `start_angle_q6` + 40 cabins × u16 = **só distância, sem qualidade** — o PDF é explícito: "the signal quality data output is sacrificed". Ângulo de cada amostra é interpolado entre os start_angles de capsules consecutivas: θᵢ = θₐ + AngleDiff(θₐ, θₐ₊₁)/40 · i (exige buffer de 1 capsule).
- **Ultra Dense Capsule `0x86`** (implementado no SDK v2.1.0, não consta no PDF v1.0): capsule com timestamp + dev_status + 32 cabins × 5 bytes, cada cabin carrega **2 amostras** (64 pontos/capsule) **com qualidade** (campos `qualityl_distance_scale` + nibbles de `qualityh_array` — ver `handler_capsules.cpp:951-1044`).
- Qual dos dois o S3 responde no modo típico só se confirma com o hardware na mão (Fase 0). O decoder deve ler o ANS_TYPE e suportar ambos.

**SDK:** driver C++ (BSD 2-clause; demos GPLv3) com canais serial/TCP/UDP; normaliza tudo para `sl_lidar_response_measurement_node_hq_t` (`angle_z_q14`: graus = q14·90/16384; `dist_mm_q2`: mm = q2/4; `quality` u8; `flag` sync). Demo de referência: `app/ultra_simple`. Structs de pacote em `sdk/include/sl_lidar_cmd.h` — junto com o PDF do protocolo, suficiente para decoder próprio sem compilar o SDK.

## 3. Arquitetura

Duas peças desacopladas, comunicando por WebSocket em localhost:

```
[RPLIDAR S3] ──UART 1M baud──> [Bridge Python]──ws://localhost──> [Renderer Web (WebGL)]
                                    │  ▲                                │
                                    ▼  │ replay                        ▼
                              [Gravações .scans]              [MediaRecorder 9:16 /
                                                               stills PNG 4:5]
```

### 3.1 Bridge (Python 3.13 global, sem venv)

- **Responsabilidade:** abrir a serial (pyserial, 1M baud), falar o protocolo Slamtec, decodificar pacotes em varreduras completas (arrays de `{ângulo, distância, qualidade}`), servir via WebSocket (`websockets` lib), gravar e reproduzir.
- **Protocolo de aquisição:** decoder próprio em Python, seguindo o PDF oficial LR001 + structs de `sl_lidar_cmd.h`. Estratégia em dois níveis:
  1. **MVP:** modo Legacy (SCAN 0x20, 5 bytes/nó com qualidade) — universal, valida o pipeline ponta a ponta.
  2. **Full:** modo DenseBoost (EXPRESS_SCAN 0x82) — 32 kHz reais. Na conexão, consultar `GET_LIDAR_CONF` (modo típico + ANS_TYPE) e decodificar o formato reportado: Dense 0x85 (interpolação angular entre capsules) e/ou Ultra Dense 0x86. A 1M baud o volume é ~100 KB/s; Python dá conta com folga.
- **Timing do protocolo:** GET_HEALTH antes de iniciar scan; STOP → aguardar ≥10 ms; RESET → aguardar ≥500 ms; RPM medido pelo ΔT entre flags S=1 (HUD).
- **Formato de mensagem WS (JSON por varredura):** `{t: timestamp_ms, pts: [[deg, mm, q], ...]}` — uma mensagem por volta completa (sync via flag bit). Binário (ArrayBuffer) fica como otimização se JSON gargalar.
- **Gravação:** arquivo JSONL (`.scans.jsonl`) — uma linha por varredura, com timestamp. Trivial de versionar, inspecionar e reproduzir.
- **Replay:** `--replay arquivo.jsonl [--loop] [--speed 1.0]` — reproduz com timing original; renderer não sabe a diferença entre live e replay.
- **CLI:** `python bridge.py --port COM4 [--record out.jsonl] [--replay in.jsonl]`.

### 3.2 Renderer (HTML + WebGL2, single file ou poucos arquivos, zero build)

- **Responsabilidade:** receber varreduras via WS, manter buffers de pontos com histórico, renderizar via pipeline de shaders, exportar vídeo/stills.
- **Pipeline de render (ping-pong de framebuffers):**
  1. **Point pass** — pontos polares → cartesiano, desenhados com tamanho/intensidade mapeados de qualidade e distância.
  2. **Persistence pass** — feedback buffer com decay exponencial (fósforo de radar): frame atual soma sobre o anterior × fator de decaimento.
  3. **Efeitos** — bloom barato (blur separável), distorção sutil, grão animado.
  4. **Dither pass** — quantização final da luminância via matriz de dithering (preset ativo) para 1-bit ou paleta reduzida.
  5. **Composição** — enquadramento 9:16 ou 4:5, grid polar sutil, tipografia mínima (specs do sensor como HUD discreto).
- **Sem dependências externas** (CSP-friendly, roda de `file://` ou servidor local do bridge).

## 4. Requisitos funcionais

| ID | Requisito | Prioridade |
|---|---|---|
| F1 | Conectar ao S3 via COM port a 1M baud, health check, iniciar scan | P0 |
| F2 | Decodificar varreduras completas (ângulo/distância/qualidade) e publicar via WebSocket | P0 |
| F3 | Renderizar nuvem polar em tempo real ≥30 fps com persistência configurável | P0 |
| F4 | Gravar sessões em JSONL e reproduzir com timing original (loop, speed) | P0 |
| F5 | Presets visuais comutáveis por tecla (1–4) em tempo real | P0 |
| F6 | Export de vídeo 1080×1920 via MediaRecorder (WebM; conversão MP4 fora do escopo do app) | P1 |
| F7 | Export de still PNG em alta resolução (2160×2700, 4:5) via render offscreen | P1 |
| F8 | Painel de ajuste ao vivo (decay, ganho, escala de zoom, rotação, densidade de dither) — oculto na gravação | P1 |
| F9 | Auto-reconexão do WS e da serial em caso de queda | P2 |
| F10 | Controle de RPM do motor via `MOTOR_SPEED_CTRL` como parâmetro criativo (10–20 Hz: densidade angular vs. refresh) | P2 |

## 5. Requisitos visuais — presets

O experimento compara estéticas; cada preset é um conjunto de parâmetros do mesmo pipeline, não código separado.

| # | Preset | Descrição |
|---|---|---|
| 1 | **Fantasma 1-bit** | Branco sobre preto absoluto, ordered dithering Bayer 8×8 na saída, persistência curta. Estética xerox/risograph. |
| 2 | **Fósforo** | Verde P1 (ou âmbar P3) sobre preto, persistência longa com decay, bloom, scanlines sutis, blue-noise dither. Estética radar/CRT militar. |
| 3 | **Feitiçaria** | Paleta consumida dos tokens da skill `feiticaria-design-system` (cores, tipografia do HUD). O estudo já sai brandado para o perfil. |
| 4 | **Térmico** | Qualidade do retorno mapeada em gradiente (frio→quente) quantizado por dithering; movimento entre varreduras destacado. |

**Mapeamentos de dados obrigatórios** (o dado deve ser legível na imagem — não é textura aleatória):
- Distância → posição radial (zoom configurável; log opcional para cenas grandes).
- Qualidade do retorno → intensidade/tamanho do ponto. **Restrição de protocolo:** qualidade existe no modo Legacy e no formato Ultra Dense 0x86; o formato Dense 0x85 transmite só distância ("signal quality sacrificed", PDF oficial). Se o S3 responder 0x85, fallback: intensidade constante + realce por movimento.
- Delta temporal entre varreduras (movimento na cena) → realce (pontos que mudaram brilham mais). Este mapeamento não depende de qualidade — é o fallback universal.
- Sweep de varredura (posição angular atual) opcional como elemento gráfico.

O preset **Térmico** (qualidade → gradiente) fica condicionado à disponibilidade de qualidade no modo denso; se indisponível, o gradiente mapeia velocidade de mudança (delta entre voltas) em vez de qualidade.

**Elementos de composição:** grid polar discreto com marcas de distância reais (1 m, 5 m, 10 m…), HUD tipográfico mínimo (modelo do sensor, RPM, pontos/s), assinatura Feitiçaria Industrial. Tudo desligável.

## 6. Requisitos não-funcionais

- **Latência live** sensor→pixel < 150 ms (uma volta a 10 Hz = 100 ms; o pipeline não pode adicionar mais que ~50 ms).
- **Render** ≥ 30 fps sustentados em 1080×1920 na GPU do notebook.
- **Zero build step** no renderer (abrir HTML e funciona); bridge só com pyserial + websockets.
- **Windows-first** (máquina do Matheus), sem elevação, sem instalação de VS/toolchain C++.
- Gravações e exports pesados nascem no **scratchpad da sessão** e são movidos para a pasta do projeto depois (regra Google Drive sync).

## 7. Fases de entrega

| Fase | Entrega | Critério de aceite |
|---|---|---|
| **0 — Handshake** | Bridge conecta no S3, imprime device info + health, enumera scan modes via GET_LIDAR_CONF (nomes, sample rate, ANS_TYPE do modo típico), dump cru de uma volta | Device info correta (MajorModel 8 = S3); lista de modos com ANS_TYPE resolvido — decide se o decoder denso é 0x85, 0x86 ou ambos; contagem de pontos/volta coerente |
| **1 — Pipeline mínimo** | Scan padrão → WS → canvas com pontos crus + persistência simples | Silhueta reconhecível da sala em tempo real, mão acenando visível |
| **2 — Estética** | Pipeline WebGL completo (4 passes), presets 1 e 2, painel de ajuste | Preset Fósforo screenshotado é "postável" sem retoque |
| **3 — Captura** | Gravação/replay JSONL, presets 3 e 4, export vídeo + stills | Replay determinístico do mesmo take em 4 presets; WebM 9:16 e PNG 4:5 exportados |
| **4 — DenseBoost** | Decoder ultra dense capsule (32 kHz) | Densidade de pontos ~4× vs modo padrão, sem drop de volta |
| **5 — Publicação** | Sessão de captura dirigida (cenas: sala, corpo em movimento, objetos) + curadoria | 1 Reel + carrossel selecionados |

Fase 4 pode adiantar ou atrasar sem bloquear a 5 — o modo padrão já produz imagem publicável.

## 8. Riscos e mitigações

| Risco | Impacto | Mitigação |
|---|---|---|
| Modo Legacy do S3 tiver taxa de amostragem baixa demais para imagem densa (protocolo confirma: taxa é reduzida no SCAN 0x20) | Estética "rala" no MVP | Persistência acumula voltas; Fase 4 (DenseBoost) resolve de vez |
| Bug de fase angular no decoder denso (0x85/0x86 interpolam ângulo entre start_angles de capsules consecutivas — exige buffer de 1 capsule e tratamento do flag S de reinício) | Pontos "rasgados" | Fórmula oficial no PDF LR001 (Fig. 4-16); validar contra `simple_grabber` compilado OU RoboStudio; referência de decodificação em `handler_capsules.cpp` |
| S3 responder Dense 0x85 no modo típico → sem campo de qualidade | Preset Térmico e mapeamento qualidade→intensidade degradados | Fallback já especificado na §5 (delta de movimento); qualidade permanece disponível no modo Legacy para stills |
| JSON no WS gargalar com 32k pts/s | Frame drop | Migrar payload para ArrayBuffer binário (protocolo já previsto) |
| MediaRecorder gerar WebM com frame pacing irregular | Vídeo com judder | Alternativa: captura OBS da janela; ou export frame-a-frame PNG + ffmpeg |
| Driver CP2102 ausente no Windows | Sensor não enumera COM port | Driver incluso no SDK (`tools/cp2102_driver`) |
| GPLv3 dos demos do SDK | Contaminação de licença | Nenhum código dos demos é copiado; decoder próprio baseado nos headers BSD do SDK |

## 9. Fora de escopo (v1)

- SLAM, mapeamento, registro de múltiplas poses — é visualização de varredura única, não reconstrução.
- App empacotado/instalável; UI para terceiros.
- Conversão MP4 dentro do app (ffmpeg manual se necessário).
- Suporte a outros modelos de LIDAR (só S3, embora o protocolo padrão sirva para A-series de brinde).

## 10. Critérios de sucesso do estudo

1. Uma pessoa leiga entende em 3 s que aquilo é um sensor "vendo" o espaço.
2. O frame parado sustenta como imagem (still de carrossel), não só como vídeo.
3. O dado é real e legível — distâncias no grid batem com a sala real.
4. Assinatura estética Feitiçaria Industrial reconhecível no preset 3.
