# Meshtastic on the original PinePhone with the PineDio LoRa back cover

This repository contains everything needed to run **meshtasticd** (the Linux build of the
Meshtastic firmware) on an **original PinePhone (Allwinner A64)** fitted with the **Pine64
PineDio LoRa back cover**. The phone becomes a full Meshtastic node: it receives and relays
mesh traffic and sends your messages. You can drive it from the `meshtastic` Python CLI or
from any client that speaks the Meshtastic TCP API (for example
[gtk-meshtastic-client](https://gitlab.com/kop316/gtk-meshtastic-client)).

Upstream meshtasticd cannot talk to this back cover out of the box. The radio is not on a
SPI bus the kernel can see: it sits behind a small microcontroller that tunnels SPI over I2C.
The patch here adds a driver ("HAL") for that bridge, plus the configuration, systemd units
and recovery logic that make it reliable day to day.

> **Built on earlier work:** this port is based on
> [puurpl/pinephonepro-lora](https://github.com/puurpl/pinephonepro-lora), which got Meshtastic
> working with the same LoRa back cover on the **PinePhone Pro** (Meshtastic 2.7.x) and documented
> the tests behind it. That work in turn builds on JF002's
> [pinedio-lora-driver](https://codeberg.org/JF002/pinedio-lora-driver) and the
> [tiny-i2c-spi](https://github.com/zschroeder6212/tiny-i2c-spi) bridge firmware. See [Credits](#13-credits).

> **AI disclosure:** the port to the **original PinePhone** and to the **current Meshtastic
> firmware (2.8.3)** was **AI-assisted ("vibe coded")**. The code changes, the debugging, the test
> sweeps and **this documentation were generated with an AI assistant** (Claude, by Anthropic),
> directed and tested on real hardware by the repository owner. Everything here was run on a real
> PinePhone, but **the documentation may still contain mistakes.** Check commands before running
> them, and please open an issue if something is wrong.

> **Status:** working, and in daily use on a PinePhone 1.2 running Mobian (Debian 13 "trixie").
> Receive works well. Transmit works, but long packets are unreliable at high TX power on
> this hardware. Read [section 9](#9-known-limitation-transmit-power):
> use **11 dBm** or lower.

---

## Contents

1. [How the hardware works](#1-how-the-hardware-works)
2. [What the patch changes](#2-what-the-patch-changes)
3. [Tested setup](#3-tested-setup)
4. [Step-by-step installation](#4-step-by-step-installation)
5. [First start and verification](#5-first-start-and-verification)
6. [Configure the node](#6-configure-the-node)
7. [Start automatically when the back cover is attached](#7-start-automatically-when-the-back-cover-is-attached)
8. [Using a client app](#8-using-a-client-app)
9. [Known limitation: transmit power](#9-known-limitation-transmit-power)
10. [Troubleshooting](#10-troubleshooting)
11. [Rules that keep the bridge healthy](#11-rules-that-keep-the-bridge-healthy)
12. [Files in this repository](#12-files-in-this-repository)
13. [Credits](#13-credits)

---

## 1. How the hardware works

The PineDio LoRa back cover (schematic: *PinePhone LoRa Back Panel v1.0, 2021-04-02*) contains:

| Part | Function |
|---|---|
| **Semtech SX1262** (SX1262IMLTRT) | The LoRa radio. Driven by a **passive 32 MHz crystal**: the TCXO footprint (UX1) is **not populated**. |
| **ATtiny84** running the `tiny-i2c-spi` firmware | An I2C-to-SPI bridge at I2C address **0x28**. It drives the SX1262's NSS, RESET and SPI lines itself. |
| **PE4259** RF switch | Selects TX or RX. Its control line is driven by the SX1262's **DIO2** (through 100 Ω), so DIO2 must be set up as the RF switch. |
| **SGM2036-3.3** LDO (U4) | Makes the radio's 3.3 V supply (VDD_RADIO) from the pogo "VBUS" net, which is battery voltage unless the phone's 5 V boost is on. |
| Flex-PCB antenna | Built into the cover. |

The cover connects to the phone through the **pogo pins** on the back of the PinePhone. On the
original PinePhone:

* The pogo I2C bus is **TWI2** (`1c2b400.i2c`), which Linux exposes as **`/dev/i2c-3`**.
* The pogo interrupt pin is **PL12**, which is **line 12 of `gpiochip0` (`1f02c00.pinctrl`)**.
  Polling is used instead (see below).

### The bridge protocol (and why it needs special care)

The ATtiny84 has no SPI bus visible to Linux. To talk to the SX1262 you:

1. **Write** `[0x01, mosi_byte_1, mosi_byte_2, ...]` to I2C address 0x28. The ATtiny clocks
   those bytes out over SPI to the SX1262.
2. **Read back** the MISO bytes the SX1262 returned, **one byte per I2C read**. The ATtiny
   stores them in a **128-byte ring buffer**.

There is no length field, no framing and no error reporting. If the reader ever reads one byte
too many or too few, every later read is **shifted**: the driver receives bytes from the wrong
command. From the outside this looks like garbage packets ("Bogus RX coding rate",
"packet too short") that never stop. Most of the work in the patch goes into keeping this
link aligned and repairing it when it isn't (section 2).

Other hard limits of the ATtiny firmware:

* An I2C write can carry at most **127 bytes**, and MISO comes back through a **128-byte ring**.
  A full 255-byte LoRa packet therefore cannot be moved in one SPI transaction.
* The SX1262's **BUSY** line is **not wired to the phone**.
* If the process talking to the bridge dies **in the middle of a transaction**, the ATtiny's USI
  state machine can hang. Only a **full power-off of the phone** clears that state. A
  reboot does not.

---

## 2. What the patch changes

The patch is `patches/meshtastic-v2.8.3-pinedio-pinephone.patch`, made against
**meshtastic/firmware tag `v2.8.3.65961e2`** (commit `65961e2cd`). It touches 9 files. Everything
is enabled only when the config says `spidev: i2c-bridge`, so other hardware is unaffected.

### New file: `src/platform/portduino/I2CBridgeHal.h` (the bridge driver)

A RadioLib hardware-abstraction layer (`RadioLibHal`) that turns RadioLib's SPI and GPIO calls
into the ATtiny84 protocol. It is ported from the PinePhone **Pro** work by *puurpl*
(see Credits) and extended for the original PinePhone and for reliability:

| Feature | Why it is needed |
|---|---|
| **SPI over I2C** | Each SPI transfer becomes one I2C write `[0x01, ...]`, then exactly `len` one-byte reads. Every transfer is retried up to 3 times. |
| **Chunking of big buffer transfers** | `WriteBuffer` (0x0E) and `ReadBuffer` (0x1E) of large packets are split into shorter commands with adjusted buffer offsets. This keeps each transaction below the 127-byte write and 128-byte ring limits, with exactly the same effect on the radio. |
| **Emulated BUSY** (`Busy: 11` in the YAML) | BUSY isn't wired, so the driver reports BUSY as high until the worst-case processing time of the last command (from the SX1262 datasheet) has passed. Without this, RadioLib waits a fixed 50 ms before every command, which is far too slow. |
| **IRQ by polling** (`IRQ_GPIO_LINE: -1`) | The driver reads the SX1262 IRQ register over I2C: every 100 ms when idle, and every 15 ms for about 150 ms after activity so back-to-back packets are caught. A real GPIO IRQ (PL12) is also supported via libgpiod v2, but it was not reliable on the test unit, so polling is the default. |
| **Correct DIO1 mask** (`0x03E3`) | Only IRQs that *end* an operation (TX_DONE, RX_DONE, HEADER_ERR, CRC_ERR, CAD_DONE, CAD_DETECTED, TIMEOUT) count as an interrupt. If PREAMBLE_DETECTED or HEADER_VALID also counted, Meshtastic would read the FIFO in the middle of a packet. |
| **Truthful IRQ reads during CAD** | RadioLib spins on `digitalRead(irq)` during channel-activity detection. The driver answers from the real IRQ flags. The PinePhone Pro version always answered "1", so every CAD finished early. |
| **Ring synchronisation at start-up** | A fresh random 9-byte pattern is written into the SX1262 buffer, read back, and ring bytes are consumed until all 9 bytes match **in order**. A `GetStatus` sanity check follows, with up to 3 attempts. The older method (from JF002's driver) accepted any 2-byte tail such as `00 FF`, and could lock onto stale copies left in the ring. That caused a permanent shift after a recovery. |
| **Link health check** | Runs every 10 s, and also immediately after an I2C read error or a burst of ≥3 bad frames within 10 s. `GetStatus` must report a real chip mode, and reading back the LoRa **sync-word register (0x0740)** must return exactly what RadioLib last wrote. On a mismatch the driver flags an error and the main loop rebuilds the HAL and re-runs the whole radio init. |
| **Clean shutdown** (`term()`) | Runs on exit and on SIGTERM/SIGINT. It waits for any transfer in flight, drains the ring, puts the SX1262 in standby and leaves the ATtiny at a transaction boundary. This prevents the "hung until power-off" state. |
| **Presence probe** | The constructor checks that something ACKs at 0x28 and throws a clear error if not ("Is the back cover seated?"). |

### Changes to existing files

| File | Change |
|---|---|
| `src/platform/portduino/PortduinoGlue.cpp/.h` | New config keys `I2CDevice`, `I2CAddress`, `IRQ_GPIO_CHIP`, `IRQ_GPIO_LINE`, `IRQ_GPIO_EDGE` and `IRQ_GPIO_BIAS`, read when `spidev: i2c-bridge`. Creates the global `i2cBridgeHal`, installs the `atexit`/SIGTERM/SIGINT cleanup, and skips `SPI.begin()` and the kernel GPIO setup for the radio pins, because the ATtiny drives them. The keys are also written out in the config dump. |
| `src/platform/portduino/ConfigCheck.cpp` | Adds the new keys to the config schema, and accepts `i2c-bridge` as a valid `spidev` value. |
| `src/mesh/RadioInterface.cpp` | `initLoRa()` uses the bridge HAL (non-owning pointer, like the existing CH341 USB adapter path). |
| `src/mesh/RadioLibInterface.cpp/.h` | When a "Bogus RX coding rate" or "packet too short" frame is seen, tell the bridge HAL. A burst of these is the visible symptom of a shifted ring, and triggers the health check. |
| `src/main.cpp` | **Recovery:** on a bridge error, destroy and recreate the HAL (retrying every 3 s for up to 30 s, so reseating the cover is tolerated), then re-init the radio. If that fails, or the bridge hasn't ACKed for 30 s (back cover removed), it **exits with a failure code**, so systemd restarts it cleanly. The stock `reboot()` would `execv()` in place forever and skip the cleanup. **CPU:** a 10 ms sleep at the end of each loop when using the bridge. Without it the scheduler spins at 100 % CPU and starves the TCP API. |
| `bin/config.d/lora-pinedio-pinephone-backplate.yaml` | The hardware config for this back cover (section 4.6). |

---

## 3. Tested setup

| Item | Version |
|---|---|
| Phone | PinePhone **1.2** (original, Allwinner A64, 3 GB RAM, 4 cores) |
| OS | **Mobian**, Debian GNU/Linux 13 (trixie) |
| Kernel | `6.12-sunxi64` |
| libgpiod | 2.2.1 (`libgpiod3`, `libgpiod-dev`) |
| Meshtastic firmware | tag **`v2.8.3.65961e2`** + this patch |
| PlatformIO Core | 6.2.0 (in a Python 3.13 venv) |
| Meshtastic CLI | 2.6.0 (Debian package `python3-meshtastic`) |
| Swap | Mobian's default zram (about 1.5 GB) was enough. |

Nothing else (kernel modules, device-tree overlays or extra power settings) was needed:
`/dev/i2c-3` and the back cover's power work on a stock Mobian install.

---

## 4. Step-by-step installation

All commands run on the PinePhone, in a terminal or over SSH, as the normal user (`mobian`).
`sudo` is used where root is needed.

There are two ways to get the `meshtasticd` binary:

* **Option A: prebuilt binary (about 5 minutes).** Download the ready-made arm64 build and skip
  the compile. Follow **4.0**. It ends with the few remaining steps (back cover check, config,
  systemd).
* **Option B: build from source (about 1 hour).** Follow **4.1 → 4.7** in order.

> **Tip:** building takes about **50–60 minutes** on the PinePhone. Keep the phone **on the
> charger** and run the build inside `tmux` or `byobu`, so a dropped SSH session doesn't kill it.

### 4.0 Option A: install the prebuilt binary

The release file `meshtasticd-v2.8.3.65961e2-pinedio-pinephone-arm64.tar.gz` holds the binary
built from exactly the patch in this repository: tag `v2.8.3.65961e2`, built on the PinePhone
itself with the steps in 4.3–4.5, then `strip`ped (48 MB instead of 108 MB). It is the build that
produced the measurements in section 9.

* **Target:** arm64 (aarch64), **Debian 13 "trixie"** / current Mobian. It is dynamically linked
  against trixie's libraries, so it will probably **not** run on Debian 12, postmarketOS (musl)
  or other distributions. On those, build from source (Option B).
* **Download:** from this repository's **Releases** page (asset
  `meshtasticd-v2.8.3.65961e2-pinedio-pinephone-arm64.tar.gz`), for example:
  `wget https://github.com/mauricecyril/pinephone-meshtastic-lora/releases/download/v2.8.3.65961e2-pinedio-1/meshtasticd-v2.8.3.65961e2-pinedio-pinephone-arm64.tar.gz`

```sh
# runtime libraries (most are already present on Mobian) + i2c-tools for the back cover probe
sudo apt update
sudo apt install -y libyaml-cpp0.8 libgpiod3 libi2c0 libulfius2.7t64 liborcania2.3 libyder2.0t64 \
    libjsoncpp26 libsdbus-c++2 libusb-1.0-0 libuv1t64 libavahi-client3 libnotify4 \
    libcurl3t64-gnutls libbsd0 libssl3t64 libmicrohttpd12t64 libjansson4 i2c-tools gpiod

# unpack, check and install
tar xzf meshtasticd-v2.8.3.65961e2-pinedio-pinephone-arm64.tar.gz
cd meshtasticd-v2.8.3.65961e2-pinedio-pinephone-arm64
sha256sum -c SHA256SUMS                # must print "meshtasticd: OK"
./meshtasticd --version                # prints 2.8.3.65961e2
sudo install -m 755 meshtasticd /usr/local/bin/meshtasticd
```

Checksums:

| File | SHA-256 |
|---|---|
| `meshtasticd-v2.8.3.65961e2-pinedio-pinephone-arm64.tar.gz` | `57d03cd4da5003d0971be1c270b264c227014bfe122b5bf5676504cb4b81a158` |
| `meshtasticd` (inside) | `2b85893e9d8504b088e05954945576329c9fca2a5e5532b548888bb7c1ccb2fb` |

You still need the **configuration and service files** from this repository. Continue with
**4.2** (check the back cover), then **4.7** (systemd). For the configuration, run these
commands from the top of this repository instead of the ones in 4.6:

```sh
sudo mkdir -p /etc/meshtasticd/config.d /etc/meshtasticd/available.d /var/lib/meshtasticd
sudo cp config/config.yaml /etc/meshtasticd/config.yaml      # = upstream bin/config-dist.yaml at this tag
sudo cp config/lora-pinedio-pinephone-backplate.yaml /etc/meshtasticd/config.d/
```

> **License:** the binary is a build of Meshtastic firmware (GPL-3.0). The complete
> corresponding source is upstream tag `v2.8.3.65961e2` plus `patches/meshtastic-v2.8.3-pinedio-pinephone.patch`
> from this repository, built with the steps in 4.3–4.5.

### 4.1 Install the build dependencies

```sh
sudo apt update
sudo apt install -y git wget curl tmux build-essential pkg-config cmake \
    python3-venv python3-pip \
    libyaml-cpp-dev libjsoncpp-dev libgpiod-dev gpiod libbluetooth-dev libsdbus-c++-dev \
    libusb-1.0-0-dev libi2c-dev i2c-tools libuv1-dev libssl-dev libulfius-dev liborcania-dev \
    libavahi-client-dev libx11-dev libinput-dev libxkbcommon-x11-dev libsqlite3-dev \
    libcurl4-gnutls-dev libnotify-dev libbsd-dev
```

Optional: the Meshtastic command-line client, to configure the node and send messages:

```sh
sudo apt install -y python3-meshtastic
```

### 4.2 Check that the phone can see the back cover

Attach the LoRa back cover. Then:

```sh
sudo modprobe i2c-dev
sudo i2cdetect -l               # look for i2c-3, "mv64xxx_i2c adapter"
sudo i2cdetect -y 3             # 0x28 should show up as "28"
```

If **0x28 does not appear**, check that the cover is seated firmly and the pogo pins are clean,
then try again. Nothing below will work until 0x28 answers.

> ⚠️ Only probe the bus like this while **meshtasticd is not running**. Any stray read
> consumes a byte from the bridge's ring and shifts it under the running driver.

### 4.3 Get the Meshtastic source at the right version

```sh
cd ~
git clone https://github.com/meshtastic/firmware.git meshtastic-firmware
cd meshtastic-firmware
git checkout v2.8.3.65961e2           # = commit 65961e2cd
git submodule update --init --recursive
```

### 4.4 Apply the patch

Copy `patches/meshtastic-v2.8.3-pinedio-pinephone.patch` from this repository to the phone, then:

```sh
cd ~/meshtastic-firmware
git apply --check /path/to/meshtastic-v2.8.3-pinedio-pinephone.patch   # dry run, must print nothing
git apply /path/to/meshtastic-v2.8.3-pinedio-pinephone.patch
git status       # 7 modified files + 2 new ones (I2CBridgeHal.h and the config.d YAML)
```

The patch only applies cleanly to `v2.8.3.65961e2`. If you are on a newer tag, expect
conflicts in `main.cpp` and `PortduinoGlue.cpp`. The new HAL file itself usually needs no
changes.

### 4.5 Build

PlatformIO is installed into a virtual environment inside the source tree:

```sh
cd ~/meshtastic-firmware
python3 -m venv .venv
.venv/bin/pip install platformio
.venv/bin/pio run -e native
```

The first build downloads the Portduino framework and libraries (about 100 MB in
`~/.platformio` and 560 MB in `.pio/`), then compiles. On a PinePhone 1.2 a **first build from
a fresh clone took 63 minutes**, including the downloads. A full rebuild afterwards takes about
49 minutes. A successful build ends with:

```
native         SUCCESS   01:02:49.430
```

These exact steps (fresh clone → checkout → `git apply` → venv → `pio run -e native`) were
re-run from scratch to verify this guide, and built with no errors.

The binary is `.pio/build/native/meshtasticd` (about 100 MB, unstripped).

> If the build is killed for lack of memory, close other apps, or build with a single job:
> `.venv/bin/pio run -e native -j 1` (much slower).

### 4.6 Install the binary and the configuration

```sh
cd ~/meshtastic-firmware
sudo install -m 755 .pio/build/native/meshtasticd /usr/local/bin/meshtasticd

sudo mkdir -p /etc/meshtasticd/config.d /etc/meshtasticd/available.d /var/lib/meshtasticd
sudo cp bin/config-dist.yaml /etc/meshtasticd/config.yaml
sudo cp bin/config.d/lora-pinedio-pinephone-backplate.yaml /etc/meshtasticd/config.d/
```

`/etc/meshtasticd/config.yaml` is the stock file from the source tree, with `Lora: Module: auto`.
The radio settings come from the `config.d` file, which looks like this
(`config/lora-pinedio-pinephone-backplate.yaml` in this repository):

```yaml
Meta:
  name: PineDio LoRa backplate on the original PinePhone (I2C bridge)
  support: community
Lora:
  Module: sx1262
  CS: 0                  # virtual pin numbers: the ATtiny drives the real pins
  IRQ: 10
  Busy: 11               # enables the emulated BUSY timing (strongly recommended)
  spidev: i2c-bridge     # use the I2C bridge HAL instead of a kernel SPI device
  I2CDevice: /dev/i2c-3  # pogo I2C bus on the ORIGINAL PinePhone
  I2CAddress: 0x28
  IRQ_GPIO_CHIP: 1f02c00.pinctrl
  IRQ_GPIO_LINE: -1      # -1 = poll the radio over I2C (recommended); 12 = use PL12
  IRQ_GPIO_EDGE: rising
  DIO2_AS_RF_SWITCH: true   # REQUIRED: DIO2 drives the PE4259 TX/RX switch
```

Key points:

* **`DIO2_AS_RF_SWITCH: true` is required.** Without it the RF switch never changes to TX,
  and nothing you send leaves the phone.
* **Do not set `DIO3_TCXO_VOLTAGE`**. This back cover has a plain crystal, not a TCXO.
* **Keep `IRQ_GPIO_LINE: -1`** unless `sudo gpiomon -c gpiochip0 -e both 12` shows PL12
  toggling on every received and sent packet.
* Optional: set `Logging: LogLevel: debug` in `config.yaml` while you are testing. The radio
  log lines below need it.

### 4.7 Install the systemd service

Copy the files from `systemd/`, `scripts/` and `config/` in this repository:

```sh
sudo install -m 755 scripts/pinephone-lora-present /usr/local/sbin/
sudo install -m 644 config/i2c-dev.conf /etc/modules-load.d/i2c-dev.conf
sudo install -m 644 systemd/meshtasticd.service \
                    systemd/meshtasticd-lora-detect.service \
                    systemd/meshtasticd-lora-detect.timer /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now meshtasticd.service meshtasticd-lora-detect.timer
```

Section 7 explains what these units do.

---

## 5. First start and verification

Follow the log:

```sh
journalctl -u meshtasticd -f
```

A good start looks like this, in order:

```
I2CBridgeHal: opened /dev/i2c-3 addr 0x28
I2CBridgeHal: no IRQ GPIO configured, will poll the SX1262 IRQ register over I2C
Activate sx1262 radio on SPI port i2c-bridge
I2CBridgeHal: synchronizing ATtiny84 buffer...
I2CBridgeHal: buffer sync OK after 26 bytes (status 0x22)
Start meshradio init
Final Tx power: 11 dBm
SX126x init result 0
sx1262 init success
```

These lines also appear at start-up in stock meshtasticd and are **harmless**:
`No radio instance available to provide entropy`, `Can't open/read /prefs/uiconfig.proto` and
`Can't open/read /prefs/cannedConf.proto`.

Then, as packets from nearby nodes arrive:

```
Lora RX (id=0x... fr=0x... to=0xffffffff, ... rxSNR=6.5 rxRSSI=-77 ...)
```

Check that the node answers on its local API:

```sh
meshtastic --host localhost --info
```

If you get a node number and the default config back, meshtasticd is working.

**Test receive:** send a message from another node on the same channel. It shows up in the log
as `Received text msg ...`.

**Test transmit:** send a short message and watch for a relay of it (the log says
`Rx someone rebroadcasting for us`), or check that another node received it:

```sh
meshtastic --host localhost --ch-index 0 --sendtext "hello from pinephone"
```

---

## 6. Configure the node

meshtasticd starts with no region set and **will not transmit until a region is set**. Use the
CLI (or a client app):

```sh
meshtastic --host localhost --set lora.region US                 # your region: EU_868, ANZ, ...
meshtastic --host localhost --set-owner "pinephone" --set-owner-short "PP"
meshtastic --host localhost --set lora.tx_power 11                # see the TX power section!
meshtastic --host localhost --get lora                            # check
```

Add your channels as usual, e.g. `--ch-add`, `--ch-set psk ... --ch-index N`, or by scanning or
pasting a channel URL with `--seturl`. Everything is saved under `/var/lib/meshtasticd`, so it
survives restarts.

`lora.tx_power` changes take effect immediately. The log prints `Final Tx power: N dBm`.

---

## 7. Start automatically when the back cover is attached

The units in `systemd/` make meshtasticd start at boot **only if the back cover is attached**,
and start it later if you attach the cover while the phone is running.

| File | Role |
|---|---|
| `/usr/local/sbin/pinephone-lora-present` | Exits 0 if something ACKs at 0x28 on `/dev/i2c-3` (3 tries, one-byte read with `i2ctransfer`). **Never touches the bus while meshtasticd runs**, because that would shift the ring. |
| `meshtasticd.service` | `ExecCondition=` runs the probe, so without the cover the unit simply stays inactive and doesn't fail. Stops with **SIGTERM** (the clean-shutdown path), and has `Restart=on-failure` (15 s apart, at most 5 times in 5 minutes). |
| `meshtasticd-lora-detect.timer` + `.service` | 30 s after boot, and then every 60 s, starts meshtasticd if it isn't running and the cover answers. |
| `/etc/modules-load.d/i2c-dev.conf` | Loads `i2c-dev` at boot, so `/dev/i2c-3` exists. |

Behaviour you can expect:

* **Boot with the cover on:** meshtasticd is running within about a minute.
* **Cover removed while running:** after about 30 s without an ACK, meshtasticd logs
  `LoRa I2C bridge has not answered ... exiting` and stops. The timer starts it again when the
  cover comes back.
* **Bridge out of sync:** the log shows `bridge out of sync (status 0x.., sync word 0x...., want 0x24b4)`,
  then a resync and a radio re-init, usually within a second or two.

To turn autostart off: `sudo systemctl disable --now meshtasticd-lora-detect.timer meshtasticd.service`.

---

## 8. Using a client app

meshtasticd serves the standard Meshtastic **TCP API on port 4403**. There is no serial port or
Bluetooth device.

* **CLI:** add `--host localhost` to every `meshtastic` command.
* **[gtk-meshtastic-client](https://gitlab.com/kop316/gtk-meshtastic-client)**: it runs fine on
  the PinePhone. Choose a **TCP/network** connection to `localhost`. It won't find a "local
  instance" or a serial device by itself, and no changes to the client are needed.
* **Other devices on your network:** they can connect to the phone's IP address on port 4403.

---

## 9. Known limitation: transmit power

**In short: set `lora.tx_power` to 11 dBm (or lower, but not 8).** At 13 dBm and above, this
back cover almost never gets a long packet through. Receive is unaffected, and short packets
work at every power level.

```sh
meshtastic --host localhost --set lora.tx_power 11
```

### What happens

* At the default **22 dBm**, *long* packets (roughly 63 bytes or more on air; about 0.7–1 s of
  airtime on LongFast) were heard by nobody, not even a node a few centimetres away. Short
  packets (24–39 bytes) at the same power were received fine (RSSI −37 dBm, SNR +10 dB nearby).
* **Software was ruled out.** In a diagnostic build, the radio's TX buffer was read back and
  matched the packet before every send. The radio reported no errors (`GetDeviceErrors` = 0),
  and `TX_DONE` arrived on time. The configuration matches the schematic.
* **The antenna and link are fine.** At *every* power level, a short traceroute packet reached a
  node two floors away at +8.5 to +13.25 dB SNR, including levels where every long message failed.

### Measurements

Setup: phone indoors, a Meshtastic node two floors away, a second node outdoors, US
LongFast-class preset (SF11/250 kHz), with long text messages of 86–87 bytes encrypted payload. A message
counts as **delivered** when another node rebroadcasts it (Meshtastic's implicit ACK); retries
are Meshtastic's normal automatic ones.

* **Sweep 2:** 18 → 5 dBm, 6 rounds, levels in descending order each round. Diagnostic build.
* **Sweep 3:** 22 → 5 dBm, 8 rounds, **shuffled order each round**. Built from exactly the
  patch in this repository.

| TX power | Sweep 2 delivered | Sweep 3 delivered | Sweep 3 1st try | RadioLib PA config (duty, hpMax, paVal) |
|---:|:---:|:---:|:---:|:---|
| 22 dBm | – | 0/8 | 0/8 | 4, 7, 22 |
| 21 dBm | – | 0/8 | 0/8 | 4, 6, 22 |
| 20 dBm | – | 1/8 | 1/8 | 3, 6, 22 |
| 19 dBm | – | 1/8 | 0/8 | 3, 5, 22 |
| 18 dBm | 0/6 | 0/8 | 0/8 | 2, 5, 22 |
| 17 dBm | 0/6 | 1/8 | 1/8 | 1, 6, 22 |
| 16 dBm | 0/6 | 0/8 | 0/8 | 2, 5, 19 |
| 15 dBm | 0/6 | 1/8 | 1/8 | 3, 3, 20 |
| 14 dBm | 0/6 | 0/8 | 0/8 | 1, 4, 20 |
| 13 dBm | 1/6 | 0/8 | 0/8 | 1, 4, 19 |
| 12 dBm | 2/6 | 4/8 | 1/8 | 3, 2, 21 |
| **11 dBm** | **5/6** | **7/8** | 6/8 | 2, 2, 21 |
| 10 dBm | 2/6 | 8/8 | 7/8 | 1, 2, 22 |
| 9 dBm | 4/6 | 7/8 | 7/8 | 1, 2, 20 |
| *8 dBm* | *1/6* | *1/8* | *1/8* | *4, 2, 13* |
| 7 dBm | 3/6 | 6/8 | 4/8 | 1, 2, 17 |
| **6 dBm** | **6/6** | **8/8** | 8/8 | 3, 1, 21 |
| 5 dBm | 3/6 | 7/8 | 7/8 | 2, 2, 11 |

How to read this honestly:

* **The cliff is solid.** At 13 dBm and above, 5 of 116 long messages got through across both
  sweeps (≈4 %).
* **Below the cliff, results vary from run to run.** Sweep 3, with the clean build and the
  shuffled order, did clearly better at 5–11 dBm than sweep 2. 10 dBm, for example, went from
  2/6 to 8/8. Some of that is chance, and some may be the order (in sweep 2 the low levels
  always came right after the hottest transmissions) or the diagnostic build's extra radio
  reads. **6 dBm (14/14) and 11 dBm (12/14) were the most consistent levels in both sweeps.**
* **8 dBm is a real weak spot** (2/14) on this unit, even though 7 and 9 dBm work.

### Why: the PA configuration, and a radio without a TCXO

RadioLib (7.8.1, used by Meshtastic 2.8) does not just change a gain value. For each dBm it
picks an *optimised* SX1262 PA configuration from a lookup table: duty cycle, **hpMax** (how
much of the high-power PA is enabled) and the requested power. The last column above shows
it. The results follow that table, not the dBm number:

* Up to 12 dBm the table uses **hpMax 1–2** (a small PA). From **13 dBm** it jumps to **hpMax 4–7**,
  which draws much more current. That is exactly where delivery collapses.
* **8 dBm** is the only low level that uses the **maximum duty cycle (4)**, which drives the PA
  harder, and it fails like the high levels.

The back cover's schematic (*PinePhone LoRa Back Panel v1.0, 2021-04-02*) shows why high PA
current hurts:

* **There is no TCXO.** The schematic note reads *"Option: UX1 Passive crystal oscillator is used by
  default"*. A plain 32 MHz crystal (load caps CY1/CY2, 10 pF) is fitted, and the UX1
  oscillator footprint is empty.
* **The radio's supply is minimal.** VDD_RADIO comes from an **SGM2036-3.3** LDO (U4), fed from the
  pogo "VBUS" net, with only about 1 µF ceramic decoupling (C16, C22, C23) and no bulk capacitor. On
  the PinePhone, the pogo **USB-5V** pin sits at **battery voltage (3.0–4.3 V)** unless the
  phone's 5 V boost is on (PinePhone wiki), so the LDO has under 1 V of headroom.

Two mechanisms fit all the data, and **we have not proven which one dominates**:

1. **Crystal drift (thermal):** the PA heats the board and the nearby crystal during the
   transmission, so the carrier frequency slides. LoRa receivers lock on at the start of a packet.
   A short packet ends before the drift matters, while a long one drifts out of tolerance. At
   SF11 every symbol is long, which makes this worse. Semtech's app note AN1200.37,
   *Recommendations for Best Performance*, covers thermal relief for exactly this reason.
2. **Supply sag:** the large PA's current pulls down the battery-fed 3.3 V rail through the pogo
   contacts and the small decoupling, which disturbs the radio during long transmissions.

Experiments that would separate the two (not yet done): compare full vs low battery at 12 dBm
(sag); compare back-to-back long packets vs packets with cool-down pauses at 15 dBm (heat); try
22 dBm with the phone's 5 V boost enabled (sag).

### Recommendations

* Use **11 dBm** (best measured power that is still reliable) or **6 dBm** (most consistent). **Avoid
  8 dBm and anything ≥ 12 dBm.**
* Meshtastic retries unacknowledged messages automatically, so an occasional miss costs a
  few seconds, not the message.
* **Hardware fix (untested):** fit a 32 MHz TCXO in **UX1** and add `DIO3_TCXO_VOLTAGE: 1.8` (or
  whatever the part needs) to the YAML. Adding bulk capacitance on VDD_RADIO could help with
  supply sag. Both need fine-pitch SMD rework.

---

## 10. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `nothing ACKs at I2C address 0x28` / `Could not initialize the LoRa I2C bridge! Is the back cover seated?` | The cover isn't attached, the pogo pins aren't making contact, or the ATtiny is hung. Reseat the cover. If 0x28 still doesn't answer, **power the phone fully off** (not reboot), wait 10 s and power it on again. |
| 0x28 answers, but meshtasticd keeps failing the sync, or every received packet is garbage | The ATtiny's ring is misaligned, or it is hung. Stop meshtasticd with `sudo systemctl stop meshtasticd` (never `kill -9`). If restarting doesn't help, do a **full power-off**. |
| Endless `Bogus RX coding rate` / `Ignore received packet too short` | A shifted ring. This patch detects it and re-initialises on its own. If you see it with another build, that build doesn't have the health check. |
| Receives fine, but nobody hears you | Check that `DIO2_AS_RF_SWITCH: true` is set, that a region is set, and that `--get lora.tx_enabled` is `True`. Then **lower `lora.tx_power` to 11** (section 9). |
| Short messages get through but long ones don't | This is the TX power limitation (section 9). Use 11 dBm (or 6), and avoid 8 dBm and ≥ 12 dBm. |
| `meshtasticd` uses 100 % CPU | You are running a build without the 10 ms loop sleep in `main.cpp`. |
| Client app finds no device | Connect over TCP to `localhost` (port 4403). There is no serial device. |
| Service is "inactive (condition failed)" | The probe didn't find the cover. Attach it; the timer starts the service within a minute. |

Useful commands:

```sh
journalctl -u meshtasticd -b --no-pager | tail -50
journalctl -u meshtasticd -f | grep -E "Lora RX|Started Tx|Final Tx|out of sync|error"
systemctl status meshtasticd meshtasticd-lora-detect.timer
meshtastic --host localhost --nodes
meshtastic --host localhost --traceroute '!<node id>'
```

---

## 11. Rules that keep the bridge healthy

1. **Never `kill -9` meshtasticd.** Use `sudo systemctl stop meshtasticd` (SIGTERM). SIGKILL
   skips the clean shutdown and can hang the ATtiny until a full power-off.
2. **Don't touch `/dev/i2c-3` while meshtasticd runs**: no `i2cdetect` and no `i2cget`. Each
   read consumes a byte from the bridge's ring.
3. **Only one program may talk to the bridge at a time.** Don't run JF002's
   `pinedio-lora-driver` test tools while meshtasticd is running.
4. **If in doubt, power off fully.** A reboot keeps the cover powered. A power-off resets the ATtiny.

---

## 12. Files in this repository

```
patches/meshtastic-v2.8.3-pinedio-pinephone.patch   the source patch (against tag v2.8.3.65961e2)
LICENSE                                             GPL-3.0 (same as Meshtastic firmware)
(Releases page) meshtasticd-…-arm64.tar.gz          prebuilt arm64 binary for Option A, with .sha256
config/config.yaml                                  stock main config (upstream config-dist.yaml) → /etc/meshtasticd/
config/lora-pinedio-pinephone-backplate.yaml        radio config → /etc/meshtasticd/config.d/
config/i2c-dev.conf                                 → /etc/modules-load.d/
systemd/meshtasticd.service                         → /etc/systemd/system/
systemd/meshtasticd-lora-detect.service             → /etc/systemd/system/
systemd/meshtasticd-lora-detect.timer               → /etc/systemd/system/
scripts/pinephone-lora-present                      back-cover probe → /usr/local/sbin/
```

---

## 13. Credits

* **JF002**: [pinedio-lora-driver](https://codeberg.org/JF002/pinedio-lora-driver), the
  original reverse-engineering of the ATtiny84 I2C-to-SPI protocol and its sync procedure.
* **puurpl**: [pinephonepro-lora](https://github.com/puurpl/pinephonepro-lora), the PinePhone Pro
  Meshtastic port with the PineDio back cover, including the test results and the original I2C bridge HAL
  this work is based on. If you have a PinePhone Pro, start there.
* **lupyuen**: [pinephone-lora](https://github.com/lupyuen/pinephone-lora), early notes on the
  PineDio back cover.
* **Pine64**: the PinePhone, the LoRa back cover and its schematic.
* **Meshtastic**: [meshtastic/firmware](https://github.com/meshtastic/firmware) (GPL-3.0). The
  patch is a derivative work and is under the same license.
* **AI assistance:** the port, the tests and this documentation were produced with Claude (Anthropic)
  as an AI coding assistant, and verified on real hardware. Mistakes are possible; corrections are welcome.
