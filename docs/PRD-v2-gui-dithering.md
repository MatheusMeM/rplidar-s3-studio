# PRD v2 — LIDAR Studio: GUI, ciclo de vida e motor de dithering real

**Versão:** 1.0 — 2026-07-23
**Base:** v1 entregue e validada com hardware (ver `PRD_visualizador_lidar_s3.md` + `PLANO_implementacao_2026-07-23.md`). Este PRD cobre a evolução, não repete o que já existe.

---

## 1. Problemas diagnosticados na v1 (com evidência)

| # | Problema | Causa raiz |
|---|---|---|
| P1 | **Fundo "sal e pimenta"** — pixels soltos acesos no preto vazio (screenshot `preset1.png`/`cdp_p1.png`) | O grão aditivo é somado ao luma **antes** da quantização; sem dead-zone, preto puro (0.0) + grão (±0.011) + threshold do dither ocasionalmente arredonda para o nível 1. Em paleta 1-bit, isso é um pixel 100% branco no vazio. |
| P2 | Operação por CLI (`--port COM8 --scan-mode 2 --record ...`) | v1 priorizou o pipeline; UX de operação ficou de fora do escopo. |
| P3 | Processo pendurado + **motor girando** se o processo morrer sem Ctrl+C | STOP só é enviado no encerramento gracioso; kill forçado deixa o S3 varrendo sozinho. |
| P4 | Dithering limitado (Bayer 8×8 fixo + IGN) e paleta acoplada ao preset | Arquitetura v1 trata dither/paleta como detalhe do preset, não como dimensões independentes. |
| P5 | Captura de tela do browser flaky (screenshot pega frame antes dos dados) | `--screenshot` do Edge headless dispara cedo; resolvido com captura via CDP com espera real (`cdp_shot.py`, já prototipado). |

## 2. Escopo v2 — visão

Um estúdio operável com um duplo clique: abre o browser, o painel controla o sensor de ponta a ponta, os algoritmos de dithering e paletas são módulos trocáveis ao vivo, e a máquina fica limpa quando você fecha — sem processo residual e com o motor sempre parado, mesmo em morte anormal.

## 3. Requisitos

### 3.1 Motor de dithering v2 (pesquisa: Wikipedia "Dither")

Dither e paleta viram **dimensões independentes** selecionáveis na UI (preset = combinação inicial editável).

**Ordered (GPU, tempo real):**
- Bayer 2×2, 4×4, 8×8 (padrão cross-hatch clássico).
- Halftone clustered-dot (pontos estilo jornal) e line screen (45°).
- Blue noise — textura 64×64 void-and-cluster pré-computada, embutida em base64 (aparência orgânica, próxima de error diffusion, sem custo).
- IGN mantido como opção "animated noise".

**Error diffusion (CPU/JS, o "dither de verdade"):**
- Floyd–Steinberg (7/16, 3/16, 5/16, 1/16 — fine-grained, o clássico).
- Atkinson (difunde só 3/4 do erro — contraste Mac 1-bit, estoura sombras/altas luzes de propósito).
- Jarvis-Judice-Ninke e Stucki (kernel maior, limpo e sharp).
- Sierra Lite (barato, qualidade próxima de FS).
- **Estratégia de performance:** error diffusion roda em buffer reduzido (pixel scale ≥2×) em tempo real; no still (tecla S) roda sempre em resolução plena. Implementação em `Uint8ClampedArray`/typed arrays, single-pass serpentine.

**Regras transversais:**
- **Dead-zone obrigatória (corrige P1):** luma abaixo de `floor` (default 0.02) → nível 0 sem exceção; grão nunca é aplicado abaixo do floor. Fundo preto puro fica preto puro em qualquer combinação.
- Grão vira parâmetro explícito (default 0 nos presets 1-bit).
- **Pixel scale** 1×–4×: pipeline renderiza em resolução dividida e upscale nearest — dither "gordo" retrô autêntico e error diffusion viável a 30 fps.
- Gamma correto: quantização em espaço linear, saída sRGB.

### 3.2 Paletas trocáveis (pesquisa: Lospec / fornaxvoid — hardware palettes)

Dropdown de paleta + editor de cores (color pickers) + salvar como custom (localStorage):

| Paleta | Tons |
|---|---|
| 1-bit Floral | `#000000` / `#F7F5EB` (tokens da marca) |
| Fósforo P1 (verde) | preto-verde / `#33FF33` (2 ou 4 níveis) |
| Fósforo P3 (âmbar) | preto / `#FFB000` |
| Game Boy DMG | `#0F380F #306230 #8BAC0F #9BBC0F` |
| Game Boy Pocket | 4 cinzas esverdeados |
| CGA mode 4 pal. 1 | preto/ciano/magenta/branco |
| C64 (subset 8) | paleta VIC-II clássica |
| Feitiçaria | `#000000 #666361 #A8E05E #B7AED9 #F7F5EB` (tokens da skill) |
| Térmica | gradiente frio→quente quantizado |
| Custom 1..N | definidas pelo usuário no editor |

Qualquer paleta funciona com qualquer algoritmo (quantização para a cor mais próxima da paleta + difusão/threshold do erro).

### 3.3 Modo ASCII (dithering por caractere)

- Grade de células configurável (8–24 px); cada célula amostra o luma médio e vira um glifo do ramp.
- Ramps predefinidos: ` ·:-=+*#%@`, blocos `░▒▓█`, braille denso; ramp custom editável.
- Fonte mono da marca (JetBrains Mono), cor pela paleta ativa; fundo respeita dead-zone.
- Renderizado no canvas 2D (mesmo canvas do HUD) — export de vídeo e still funcionam sem mudança.

### 3.4 GUI no browser (elimina CLI — P2)

O bridge ganha **API de controle REST** (`GET /api/ports`, `/api/status`, `/api/recordings`; `POST /api/start {source, port, scan_mode, rpm}`, `/api/stop`, `/api/record {on/off}`, `/api/quit`), e o visualizador ganha um **drawer de controle**:

- Fonte: dropdown de portas COM (com descrição USB, CP210x destacado) · Simulador · Replay (lista de `capturas/*.jsonl`).
- Scan mode: Standard / DenseBoost / UltraDense (com sps e max range do handshake) + RPM.
- Gravação: toggle com nome automático `capturas/AAAA-MM-DD_HHMM_<modo>.jsonl`.
- Status ao vivo: modelo, fw, health, pts/s, voltas gravadas.
- Painel visual: preset, algoritmo de dither, paleta, pixel scale, floor, grão, decay, glow, ganho, alcance, aspecto — tudo persiste em localStorage.
- Nenhum fluxo de uso exige terminal.

### 3.5 Launcher 1 clique + ciclo de vida limpo (P3)

- **`LIDAR Studio` (atalho)** → `launcher.vbs` roda `pythonw bridge.py` (sem janela de console) e abre o browser default em `http://localhost:8000`.
- **Instância única:** lock na porta; segundo clique só reabre o browser.
- **Auto-shutdown (configurável — página à parte):** `viz/config.html` (link no drawer) com toggle liga/desliga + campo de segundos; a escolha grava em `bridge/config.json` e **persiste entre sessões**. Quando ligado, sem nenhum cliente WS por N segundos o bridge para o scan, **para o motor** e encerra o processo. Fechou a aba → máquina limpa em ≤N s. Default: ligado, 120 s. Botão "ENCERRAR" no drawer chama `/api/quit` para saída imediata independentemente da config.
- Log em arquivo (`bridge/log/bridge.log`, rotativo) já que não há console.
- Idle com página aberta e sensor parado: < 2% CPU.

### 3.6 Failsafe do motor — defesa em profundidade (P3)

1. **Saída normal:** `try/finally` + `atexit` + handlers de sinal (SIGINT/SIGTERM/SIGBREAK) → STOP + `MOTOR_SPEED_CTRL(0)` + close serial.
2. **Morte anormal (kill forçado, crash):** o bridge, ao abrir a serial, spawna um **watchdog** mínimo (`lidar_guard.pyw`, ~0% CPU: bloqueia em `WaitForSingleObject` no handle do processo pai). Se o bridge morrer sem gravar o marker de saída limpa, o watchdog abre a COM, envia STOP + RPM 0, e sai. Se a porta estiver ocupada (bridge novo já subiu), sai sem fazer nada.
3. **Recuperação:** handshake sempre inicia com STOP (já existe na v1) — religar o app conserta qualquer estado.
4. **Critério:** matar `python.exe` no Task Manager com o sensor varrendo → motor parado em ≤5 s, nenhum processo residual.

### 3.7 Ferramenta de captura (P5)

- `tools/shot.py` (promover o `cdp_shot.py` do scratchpad): screenshot determinístico via CDP com espera real, usado para QA e para documentar o estudo. Parâmetros: URL (com `?preset=&range=`), espera, resolução.

## 4. Fora de escopo v2

- Instalador/empacotamento (PyInstaller) — atalho .vbs basta.
- Streaming remoto, múltiplos sensores, SLAM.
- Conversão MP4 embutida.

## 5. Fases de entrega

| Fase | Entrega | Aceite |
|---|---|---|
| **A — Ciclo de vida** | Launcher, pythonw, lock de instância, auto-shutdown por heartbeat, watchdog failsafe, API `/api/quit` | Duplo clique → viz com dados < 5 s; fechar aba → 0 processos em ≤60 s; kill forçado com sensor girando → motor para ≤5 s |
| **B — Dither v2** | Dead-zone + gamma linear, ordered completo (Bayer 2/4/8, halftone dot/line, blue noise), pixel scale, error diffusion (FS, Atkinson, JJN, Stucki, Sierra Lite) meia-res + still full-res | Fundo preto sem nenhum speckle em todos os modos; FS a 30 fps em pixel scale 2×; still 4:5 com FS full-res |
| **C — Paletas** | Quantização por paleta arbitrária, 9 paletas de fábrica, editor + custom em localStorage | Trocar paleta/algoritmo ao vivo sem reload; Game Boy DMG fiel aos hex canônicos |
| **D — ASCII** | Modo texto com ramps predefinidos e custom | Export vídeo/still funcionando no modo ASCII |
| **E — Painel de controle** | API REST completa + drawer (portas, scan mode, RPM, gravação, replay picker, status) | Sessão inteira (conectar → gravar → replay → exportar) sem tocar no terminal |

## 6. Riscos

| Risco | Mitigação |
|---|---|
| Error diffusion full-res não segura 30 fps | Pixel scale ≥2× no realtime (estética desejada); full-res só no still |
| `pythonw` sem console esconde crash | Log rotativo em arquivo + status/last-error na API |
| Watchdog vira processo órfão | Watchdog bloqueia no handle do pai e tem timeout absoluto (10 min); sai sozinho |
| Porta COM ocupada por instância zumbi | Lock de instância única + retry com mensagem clara na UI |
| Heartbeat perdido com aba em background (throttling do browser) | Heartbeat via WS (não é timer JS puro — o próprio socket aberto conta como cliente vivo) |

## 7. Referências

- Algoritmos: Wikipedia — [Dither](https://en.wikipedia.org/wiki/Dither) (ordered/Bayer, void-and-cluster blue noise, Floyd–Steinberg, JJN, Stucki, Atkinson 3/4, Sierra, halftone).
- Paletas de hardware: [Lospec hardware palettes](https://lospec.com/palette-list/tag/hardware), [fornaxvoid.com/colorpalettes](https://www.fornaxvoid.com/colorpalettes/), [Game Boy palettes (HerrZatacke)](https://github.com/HerrZatacke/gb-palettes).
- Evidência dos problemas: screenshots em scratchpad da sessão (`preset1.png`, `cdp_p1.png`, `real_termico.png`).
