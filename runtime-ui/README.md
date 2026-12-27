# G27 Runtime UI (ESP32-S3)

Painel web local para **visualizar e configurar em tempo real** o volante Logitech G27
emulado pelo firmware ESP32-S3 (`046d:c29b`, serial USB `G27-ESP32S3`).

- Backend: Python 3 stdlib + `aiohttp` (já instalado). Sem `pip install`, sem pyserial/evdev.
- Frontend: HTML/CSS/JS puro, sem build e sem CDN (funciona offline).
- Endereço: **http://localhost:8727**

## Rodar

```sh
./run.sh                       # http://127.0.0.1:8727
./run.sh --host 0.0.0.0        # expor na LAN
./run.sh --no-uart             # não abrir a UART
G27_UART=/dev/ttyUSB0 ./run.sh # forçar a porta de log
G27_MAX_FORCE_PCT=40 ./run.sh  # limite de segurança das forças (padrão 60%)
```

Em segundo plano: `nohup ./run.sh > server.log 2>&1 &`

Testes (stdlib `unittest`, não abrem a serial e não enviam forças):

```sh
python3 -m unittest -v                         # 86 testes
python3 tests/smoke.py --require-device        # contra o servidor rodando (só GET + 1 frame WS)
```

## O que o painel faz

| Painel | Conteúdo |
|---|---|
| **Volante & Pedais** | volante SVG girando pelo ângulo (`(raw/16383·2−1)·range/2`), raw, barras de Embreagem/Freio/Acelerador, marcha (evdev) + posição X/Y do câmbio (UART, ~1 Hz) sobre as zonas de detecção do firmware, D-pad, 23 botões e paddles. |
| **Configuração** | range (slider + 200/360/540/720/900), 5 LEDs de RPM clicáveis + varredura, autocenter, ganho global, combinar pedais, mapeamento de eixos (salvo em `config.json`). Controles sem permissão ficam desabilitados com o motivo e link para a regra udev. |
| **Force Feedback** | PARAR TODAS AS FORÇAS (botão e tecla **Esc**), força constante −100…+100 %, testes de mola/amortecedor/atrito/senoide com padrões baixos (20–25 %), envio de comando cru de 7 bytes com presets. |
| **Dispositivo & UART** | caminhos detectados (evdev, js, hidraw, sysfs, LEDs, UART), permissões R/W por caminho, info USB, telemetria do firmware (uptime, resets, homing, range, BTN_CTRL, comandos FFB) e log UART ao vivo com filtro, ocultar periódicos e pausa. |

## Descoberta de dispositivos

Varredura a cada 1,5 s (replug não derruba o servidor):

1. `/sys/bus/hid/devices/0003:046D:C29B.*`, com driver, `hidraw/`, `input/inputN/{eventM,jsK}`, atributos `range`, `combine_pedals` (e `autocenter`, `gain`, … se existirem) e `leds/*::RPM1..5/brightness`;
2. fallback: `/sys/class/input/event*/device/id/{vendor,product}`;
3. fallback: `/dev/input/by-id/usb-Logitech*G27_Racing_Wheel*`;
4. UART: `/dev/serial/by-id/*1a86*` (QinHeng) e depois outros conversores (10c4, 0403). A porta USB-JTAG nativa do ESP32 (`303a:1001`) **nunca** é escolhida automaticamente.

Quando o par (bus/devnum, event, hidraw, uart) muda, os descritores antigos são fechados e reabertos.

### Mapeamento de eixos

O descritor HID do firmware (`main.cpp`) declara os bytes acelerador, freio e embreagem com
os usages **Z, Rz, Y**, nessa ordem. Por isso o padrão é acelerador=`ABS_Z`, freio=`ABS_RZ`,
embreagem=`ABS_Y`, todos invertidos (soltos = 255). Dá para mudar na UI ou via
`POST /api/config/mapping`. Os botões seguem a ordem do relatório do firmware: B1..B16 →
`0x120..0x12f` e B17..B23 → `0x2c0..0x2c6` (marchas 1–6 = B13–B18, paddles D/E = B5/B6,
B23 = alavanca pressionada/ré).

## API

Todas as respostas são JSON. Erros: `{"ok": false, "error": "...", "udev_rules": "..."}` (409 = sem permissão ou indisponível, 400 = parâmetro inválido).

| Método | Caminho | Corpo / query |
|---|---|---|
| GET | `/` | UI |
| GET | `/api/status` | tudo: live, sysfs, telemetry, uart, ffb, capabilities, devices, config |
| GET | `/api/state` | estado ao vivo compacto |
| GET | `/api/devices` | caminhos, permissões, info USB/evdev, regras udev |
| GET | `/api/telemetry` | telemetria agregada do firmware |
| GET | `/api/uart/log` | `?n=300&filter=texto&since=seq` |
| GET | `/api/udev` | regras udev sugeridas (texto) |
| GET | `/api/config` | config + capacidades |
| POST | `/api/range` | `{"degrees": 540}` (40–900; via sysfs, senão hidraw) |
| POST | `/api/combine_pedals` | `{"enabled": true}` (só sysfs) |
| POST | `/api/leds` | `{"mask": 31}` (bit0 = RPM1) |
| POST | `/api/leds/sweep` | `{"step_s": 0.1, "cycles": 2}` |
| POST | `/api/autocenter` | `{"strength": 20}` % (limitado a `max_force_pct`) |
| POST | `/api/gain` | `{"gain": 80}` % |
| POST | `/api/ffb/constant` | `{"level": -25, "duration_s": 3}` (% com sinal; 0 = parar) |
| POST | `/api/ffb/effect` | `{"type": "spring\|damper\|friction\|sine", "strength": 25, "duration_s": 3, "period_ms": 200, "deadband": 2, "hires": true}` |
| POST | `/api/ffb/stop` | `{}`: para tudo |
| POST | `/api/ffb/raw` | `{"hex": "11 08 90 80 00 00 00", "allow_unsafe": false}` |
| POST | `/api/config/mapping` | `{"axes": {"throttle": "ABS_Z"}, "invert": {"throttle": true}}` |
| POST | `/api/reset-esp32` | `{"confirm": true}` como `application/json`: reset de hardware do ESP32 via RTS da UART (ver abaixo). Erros: 400 sem `confirm`, 404 sem porta UART, 409 porta JTAG / em uso / reset em andamento / `--no-uart` |
| WS | `/ws` | stream de estado a ~30 Hz (`type: "state"`, linhas novas do log em `log`); aceita `{"cmd": "stop"}` |

## Force feedback: backends e segurança

- **evdev** (`/dev/input/eventN`, já é RW para o usuário via ACL): `EVIOCSFF`/`EVIOCRMFF`, `write(input_event)` para play/stop, `FF_GAIN`, `FF_AUTOCENTER`. O `hid-lg4ff` só anuncia **FF_CONSTANT, FF_GAIN, FF_AUTOCENTER**. Spring/damper/friction/periodic são tentados via `EVIOCSFF` e o erro do kernel (EINVAL) é mostrado.
- **hidraw** (`/dev/hidrawN`, hoje `crw------- root`): pacotes crus de 7 bytes do protocolo clássico da Logitech (report ID 0 + 7 bytes). Usado para mola (hi-res `0x0b`), amortecedor (`0x0c`), atrito (`0x0e`), "senoide" (trapézio `0x06` com T1=T2=0, ou seja, onda triangular), range/LEDs como fallback e o envio cru.
- **Limites**: toda magnitude é limitada a `max_force_pct` (padrão 60 %). Os padrões dos testes ficam em 20–25 %.
- **Watchdog**: a constante para sozinha após ≤3 s e os efeitos após ≤5 s. No evdev o `replay.length` também é definido, então o kernel para mesmo que o servidor trave. Pacotes crus que iniciam força também têm watchdog (envia `stop` nos slots).
- **STOP ALL** (botão, Esc, `POST /api/ffb/stop`, WS `{"cmd":"stop"}`): para e apaga todos os efeitos evdev e envia `f3 00 00 00 00 00 00` (stop em todos os slots) se o hidraw estiver acessível.
- Ao desconectar um cliente WebSocket com forças ativas, ao encerrar o servidor (SIGINT/SIGTERM) e no unplug, tudo é parado. Fechar o fd evdev faz o kernel apagar os efeitos.
- Comandos crus perigosos ficam **bloqueados** a menos que `allow_unsafe` seja marcado: `SET_WATCHDOG` (reset do device → homing), `RAW_MODE`, troca de modo/identidade e USB detach (`f8 01/09/0a/10/11`).
- ⚠ Mudar o range enquanto o volante está além do novo limite faz o firmware aplicar força máxima de batente (`FfbController::update`).

## Permissões e udev

Estado atual nesta máquina: evdev e js são RW (ACL de sessão); `hidraw5` é `crw------- root`; `range`, `combine_pedals` e `leds/*/brightness` em sysfs são `root` 0664/0644, ou seja, **sem escrita** para o usuário (EACCES). O painel mostra isso e desabilita o que não dá para usar.

`MODE`/`GROUP`/`TAG+="uaccess"` do udev **só valem para nós em /dev**, não para atributos sysfs. Atributos sysfs precisam de `RUN+=` com `chmod`/`chgrp`. Além disso, os atributos do `hid-lg4ff` são criados durante o *probe* do driver, depois do evento `add`. Por isso a regra casa com `ACTION=="bind"`. As regras sugeridas (também em `GET /api/udev` e na UI) **não são aplicadas automaticamente**:

```udev
# /etc/udev/rules.d/99-g27-esp32.rules
# Raw 7-byte Logitech FFB packets via /dev/hidraw* (uaccess = ACL for the logged-in user)
SUBSYSTEM=="hidraw", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="c29b", MODE="0660", GROUP="input", TAG+="uaccess"
# hid-lg4ff sysfs attributes (range, combine_pedals, ...)
ACTION=="bind", SUBSYSTEM=="hid", DRIVER=="logitech", ENV{HID_ID}=="0003:0000046D:0000C29B", RUN+="/bin/sh -c 'cd /sys%p && chmod 0666 range combine_pedals alternate_modes autocenter gain 2>/dev/null; true'"
# RPM LEDs: led-class devices created by hid-lg4ff (one per LED)
ACTION=="add", SUBSYSTEM=="leds", KERNEL=="0003:046D:C29B.*::RPM*", RUN+="/bin/chmod 0666 /sys%p/brightness"
```

Aplicar **sem replugar** (replugar = reiniciar o ESP32 = homing do volante):

```sh
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add  --subsystem-match=hidraw
sudo udevadm trigger --action=bind --subsystem-match=hid
sudo udevadm trigger --action=add  --subsystem-match=leds
```

Alternativa mais restrita: trocar `chmod 0666` por `chgrp input … && chmod 0664 …` e colocar o usuário no grupo `input`.

## Segurança da UART (DTR/RTS)

O circuito de auto-reset da placa usa DTR/RTS. Um reset roda o **homing**, que **move o volante**. Por isso:

- não usamos pyserial, esptool nem `idf monitor`;
- a porta abre com `os.open(path, O_RDONLY | O_NOCTTY | O_NONBLOCK)`; o termios fica raw 8N1, `CREAD | CLOCAL`, **sem `HUPCL`** (fechar não derruba DTR/RTS), 115200, sem `CRTSCTS`;
- o leitor nunca faz `ioctl` de linhas de modem (`TIOCMSET/TIOCMBIS/TIOCMBIC`) e nenhum byte é escrito (a única exceção é o reset explícito abaixo);
- o fd fica aberto o tempo todo. Se **outro processo** abrir a mesma tty (flasher, monitor), o servidor fecha a dele e **cede a porta** (status "UART cedida") para não roubar bytes, e volta a ler quando o outro sair;
- observação: no primeiro open após todas as aberturas anteriores terem fechado, o próprio kernel ativa DTR+RTS **juntos** (uma única transferência de controle no `cdc_acm`), o que não dispara o auto-reset. Com `HUPCL` desligado, os opens seguintes não mudam as linhas.

A telemetria detecta resets (`rst:0x…` ou o uptime `I (ms)` voltando para perto de zero) e mostra "RESET DETECTADO" no topo.

### Botão "⟲ Reset ESP32"

O **único** caminho que mexe nas linhas de modem é o botão do topo (com `confirm()`), que envia `POST /api/reset-esp32` com `{"confirm": true}` (`g27ui/esp_reset.py`). Nada mais faz isso: nem descoberta, nem abrir/fechar a porta, nem o WebSocket. O endpoint exige `Content-Type: application/json`, então outra página web só conseguiria chamá-lo depois de um preflight CORS, que o servidor nunca aprova.

- Sequência (igual ao "hard reset" do esptool): `TIOCMGET`, `TIOCMSET` com **DTR=0, RTS=1** (EN em nível baixo), espera de 150 ms, `TIOCMSET` com **DTR=0, RTS=0**. O DTR fica desligado o tempo todo, então o IO0 nunca vai a nível baixo e o chip faz boot normal (`SPI_FAST_FLASH_BOOT`), não ROM download/JTAG. O RTS é liberado num `finally`, mesmo se a espera for cancelada.
- Roda num `dup()` do fd **somente-leitura** do leitor. O kernel não exige `FMODE_WRITE` para `TIOCMSET` (`tty_ioctl` → `tty_tiocmset`); pelo mesmo motivo o `tcsetattr` já funciona nesse fd. Usar um `dup` evita corrida com o leitor: se ele fechar o fd no meio, o nosso continua válido e o número do fd não é reaproveitado. Se o leitor não estiver aberto, a porta é aberta somente-leitura só para o pulso. Se algum driver recusar no fd somente-leitura (EBADF/EPERM/EACCES), o pulso é refeito num segundo fd `O_RDWR` aberto com a porta já aberta, então o *activate* do driver não roda de novo e as linhas não mudam.
- Recusa a porta USB-JTAG nativa (303a / "Espressif", por nome by-id, destino do link ou `idVendor` no sysfs), uma porta em uso por outro processo (flasher/monitor), `--no-uart` e resets simultâneos. Antes do pulso, todas as forças são paradas.
- A ponte CH343 não re-enumera, então o leitor da UART continua lendo e já mostra o log de boot. O G27 (046d:c29b) some e volta com um novo `devnum`. A descoberta passa a rodar a cada 0,5 s enquanto espera, fecha e reabre evdev/hidraw sozinha, e o estado `esp_reset` (`resetting` → `waiting` → `reconnected` | `timeout` após 30 s) vai no stream WS e em `/api/status`. A UI mostra um toast enquanto espera e outro quando o G27 reconecta.

## Estrutura

```
run.sh                 inicia o servidor
g27ui/server.py        aiohttp: rotas REST, WS 30 Hz, estáticos
g27ui/service.py       descoberta periódica, evdev/hidraw/UART, ações de config, estado ao vivo
g27ui/forces.py        ForceManager: limites, watchdog, stop-all, fallback evdev→hidraw
g27ui/ffpackets.py     pacotes Logitech de 7 bytes, struct ff_effect/input_event, ioctls, clamps
g27ui/devio.py         EvdevDevice (ioctl/leitura), HidrawDevice, sysfs
g27ui/discovery.py     descoberta (raízes /sys e /dev injetáveis para testes)
g27ui/logparse.py      parser tolerante do log ESP-IDF + agregador de telemetria
g27ui/uart.py          abertura somente-leitura segura + separador de linhas
g27ui/esp_reset.py     pulso RTS do botão "Reset ESP32" (único código que mexe em DTR/RTS)
g27ui/udev.py          texto das regras udev sugeridas
static/                index.html, style.css, app.js
tests/                 unittest + smoke.py
```
