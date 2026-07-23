# RPLIDAR S3 Studio

Visualizador estético em tempo real para o LIDAR **Slamtec RPLIDAR S3** — o dado
bruto do sensor tratado como matéria-prima visual: dithering de verdade, paletas
retrô, modo ASCII e navegação 3D com os atalhos do SolidWorks.

Não é ferramenta de SLAM nem de engenharia: é um estudo visual que roda sobre
aquisição honesta do protocolo, com decodificador próprio em Python.

| Vista de topo | Isométrica | Modo ASCII |
|---|---|---|
| ![topo](docs/img/vista-topo.png) | ![iso](docs/img/vista-isometrica.png) | ![ascii](docs/img/preset-ascii.png) |

---

## O que tem aqui

- **`bridge/`** — aquisição em Python puro: fala o protocolo serial do S3 a 1 Mbaud,
  decodifica os três formatos de varredura, monta revoluções e publica por WebSocket.
  Sem SDK compilado, sem Visual Studio.
- **`viz/`** — visualizador WebGL2 em arquivo único, sem build e sem dependências.
- **`tools/shot.py`** — captura de tela determinística via Chrome DevTools Protocol
  (usada para QA das mudanças visuais).

## Início rápido

Requisitos: Python 3.11+ e um navegador com WebGL2.

```bash
pip install pyserial websockets
python bridge/bridge.py            # sobe servidor; controle tudo pelo navegador
```

Abra `http://localhost:8000`, clique em **☰ Controle**, escolha a fonte e
**Iniciar**. No Windows, `LIDAR_Studio.vbs` faz isso com um duplo clique
(sem janela de console) — ele procura `pythonw.exe` em `C:\Python313\`.

**Sem o sensor em mãos?** Escolha *Simulador*, ou *Gravação* e reproduza
`capturas/exemplo_ultradense.jsonl` — uma captura real de 140 voltas.

## Navegação 3D (padrão SolidWorks)

O dado do S3 é planar; ele é colocado no plano XY e recebe um Z de ruído
determinístico (±10 cm, ajustável) para ganhar espessura.

| Ação | Comando |
|---|---|
| Girar | arrastar botão do meio |
| Pan | `Ctrl` + botão do meio |
| Zoom | roda do mouse, ou `Shift` + botão do meio |
| Zoom to fit | `F` ou duplo-clique no botão do meio |
| Vistas padrão | `Ctrl+1..7` (frente, atrás, esquerda, direita, topo, base, isométrica) |
| Girar 15° / 90° | setas / `Shift`+setas · `Ctrl`+seta = pan |
| Presets · vídeo · still · aspecto | `1..6` · `R` · `S` · `V` |

## Dithering e paletas

Dither e paleta são dimensões independentes, trocáveis ao vivo:

- **Ordered:** Bayer 2×2 / 4×4 / 8×8, halftone de pontos, linhas 45°
- **Error diffusion:** Floyd–Steinberg, Atkinson, Jarvis-Judice-Ninke, Stucki, Sierra Lite
- **Paletas:** 1-bit, fósforo P1/P3, Game Boy DMG/Pocket, CGA, C64, térmica
- **ASCII:** grade de glifos com ramps configuráveis

![painel](docs/img/painel-controle.png)

O WebGL acumula apenas *luma*; paleta, dithering e ASCII acontecem num único
passo em JavaScript sobre um buffer reduzido (`pixel scale`), com uma
**dead-zone** que garante fundo limpo — sem o chuvisco típico de dither aplicado
sobre preto.

## Sobre o sensor

Especificações confirmadas com o hardware (S3M1, firmware 1.02):

| | |
|---|---|
| Alcance | 0,05–40 m (70% refletividade) |
| Amostragem | 32.000 pts/s · resolução angular 0,1125° |
| Varredura | 10–20 Hz · interface TTL UART a **1.000.000 baud** |

O S3 expõe **três** modos de varredura. O `GET_LIDAR_CONF` do sensor reporta:

| # | Modo | Taxa | Alcance | Resposta | Qualidade do retorno |
|---|---|---|---|---|---|
| 0 | Standard | 16 k/s | 16 m | `0x81` legacy | sim |
| 1 | DenseBoost *(típico)* | 32 k/s | 40 m | `0x85` dense capsule | **não** |
| 2 | UltraDense | 32 k/s | 40 m | `0x86` ultra dense capsule | **sim** |

O modo **UltraDense (`0x86`) não aparece no documento de protocolo público** da
Slamtec — só existe na implementação do SDK. É o único que entrega 32 kHz, 40 m
**e** o campo de qualidade, então é o modo mais interessante para visualização.
Os três decodificadores estão implementados e a seleção é automática pelo
`ans_type` reportado no handshake.

## Segurança do motor

O motor do S3 continua girando se o processo morrer sem enviar `STOP`. Três camadas:

1. Saída limpa envia `STOP` + `MOTOR_SPEED_CTRL(0)`.
2. `bridge/lidar_guard.pyw` roda como processo separado bloqueado no handle do
   processo pai (custo ~0). Se o bridge for morto à força, ele abre a porta assim
   que é liberada e para o motor.
3. Todo handshake começa com `STOP`, então religar o app conserta qualquer estado.

Há ainda auto-desligamento opcional (configurável em `/config.html`, persistido):
sem nenhuma aba aberta por N segundos, o servidor para o motor e encerra sozinho.

## Testes

```bash
python -m pytest bridge -q     # protocolo, montagem de voltas, simulador
node tools/../viz/dither.js    # (o módulo de dither também roda no Node)
```

Os testes de protocolo constroem cápsulas byte a byte e verificam checksums,
interpolação angular e os quatro fatores de escala de distância do formato `0x86`.

## Créditos e licença

Código deste repositório sob licença MIT (veja `LICENSE`).

O decodificador foi escrito a partir do documento público *RPLIDAR S-series
Interface Protocol* e dos cabeçalhos do
[rplidar_sdk](https://github.com/slamtec/rplidar_sdk) da Slamtec (SDK sob BSD
2-clause). Nenhum código dos aplicativos de demonstração do SDK (GPLv3) foi
copiado. O SDK e o PDF do protocolo **não** são redistribuídos aqui — baixe-os
direto da [Slamtec](https://www.slamtec.com/en/support#rplidar-s3) se precisar.

Algoritmos de dithering conforme descritos na
[Wikipedia](https://en.wikipedia.org/wiki/Dither); paletas de hardware
referenciadas em [Lospec](https://lospec.com/palette-list/tag/hardware).
