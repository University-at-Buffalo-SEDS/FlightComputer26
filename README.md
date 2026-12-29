# FlightComputer26 firmware

**Firmware design** · [SDD (PDF)](docs/FlightComputer26-SDD.pdf) · [Editable source](docs/sdd/README.md) · [Overleaf ZIP](docs/FlightComputer26-SDD-Overleaf.zip)

FlightComputer26 targets the STM32H523. ThreadX tasks acquire the BMI088 IMU
and BMP390 barometer, maintain the flight state, log data, and exchange
telemetry and commands over the avionics CAN-FD network.

With `CUSTOM_FLAGS` enabled, Release builds apply link-time optimization to
application C and the HAL, FileX, and ThreadX C objects. This setting lives in
the top-level CMake file so CubeMX regeneration does not remove it. Debug
builds are unchanged. Keep checking the linker report: the H523 application
flash partition remains tight, especially with simulation instrumentation.

SEDSnet's zstd joins that link too: the build requests the SDK's opt-in
`SEDSNET_ZSTD_LTO`, which compiles zstd as fat LTO objects with the
firmware's own GCC, and `SEDSNET_ZSTD_LEAN`, which leaves out zstd's
long-distance matcher and target-block-size compressor that SEDSnet's
level-1 calls never reach. Together they save about 17 KB; frames are
identical and level-1 compress/decompress time is within 2%. SDKs before
SEDSnet 6.0.2 ignore both settings.

CMake fetches rolling SEDSNet `main` and SEDS LaunchCore 4.1 (pinned commit; one bootloader copy, see [docs/launchcore-security.md](docs/launchcore-security.md)) without submodules.
LaunchCore generates linker scripts from `Bootloader/board_config.h`, packages
the application, and owns OTA and persistent-storage formats. The underglow,
startup-buzzer, and flight-state managed variables are restored from persistent
storage before network synchronization. Flight state is written when an
authoritative network value arrives; underglow and buzzer are written only once
a value has settled for 30 s, so toggling them never wears the store. The buzzer record also retains the authoritative packet
timestamp so a reliable update left in flight before a reset cannot roll the
restored state back after reboot; legacy one-byte records remain readable.

The bootloader is a LaunchCore 3.0 signing bootloader in the unchanged 16 KiB
region (compact Ed25519 verifier, HASH peripheral and CRC unit): it runs only
images signed with the team key (`keys/seds-signing.pub`), so `./build.py
build` signs the image and asks for the key passphrase; `--no-sign` (legacy
token `nosign`) builds a bench bootloader instead. See
[docs/launchcore-security.md](docs/launchcore-security.md).

## Build and flash

The legacy build interface uses positional options:

```sh
python3 build.py release factory
python3 build.py release flash-st
python3 build.py release flash-dfu
python3 build.py release clean
```

A wired factory flash also erases the LaunchCore persistent store at
0x0807C000 (16 KiB), which lies past the factory image and was otherwise kept
across reflashes. That wipes the boot identity, recovery floor, commissioning
marker (including a PENDING Stop hold), persisted flight state and the
underglow and buzzer settings; the tool lists them before flashing. Add
`keep-settings` (or `--keep-settings`) to keep the store.

A power loss during a store write does not need that erase: during the boot
phase every store check first undoes the cut-off write and keeps every older
value; other damage is still refused (docs/watchdog.md, "Power loss during a
store write").

`factory` builds the combined bootloader and confirmed Slot A image;
`bootloader`, `firmware`, and `ota` select the other image workflows. A normal
blank-board flash must use the complete factory image at `0x08000000`.

Release builds disable the USB CDC debug stack by default because flight data
uses CAN/RF. Debug builds retain USB; pass `nousb` to disable it on a debug
build as well. Telemetry publication is configured at compile time with `FC_TELEMETRY_RATE_HZ`
in `Core/Inc/telemetry_rate.h` (default: 5 Hz / 200 ms). This setting controls
both producer scheduling and the publication limiter; `LOG_RATE_GND` derives
from it rather than imposing an independent cap. Set a whole-number rate from
1 to 1000 Hz and rebuild/reflash the board. Actual throughput is limited by
sensor acquisition and link capacity; this is not a network variable.

## SD-card logging

The optional SD card must already contain a FAT filesystem. Each successful
mount creates a new `irec-<network-seconds>-<suffix>.csv`; therefore every reboot starts
a new log. Records contain network and monotonic time alongside the sensor
payload. Flight Computer data needs no load-cell calibration metadata. A
missing or unreadable card is nonfatal: acquisition, control, and SEDSNet still
start, the board publishes a rate-limited warning, and it retries the card.
Format a new card as FAT on a computer before inserting it; firmware does not
erase or reformat flight logs.

After landing (and on the pad in Startup while the network is Startup/Idle)
the flight image serves its `irec*.csv` files read-only to the GroundStation
or the RRLS over SEDSnet P2P port 4511, with a CRC-32 on every 512-byte read;
see [docs/data-pipeline.md](docs/data-pipeline.md) 8.2. CMake option
`FC_SD_SERVICE` (default ON). The `--ground-test` image does not include it
(no flash left); recover a ground-test card by hand.

The logger uses the same [CSV columns as DAQ](docs/sd-record-format.md),
including independent boot uptime ticks, nominal clock frequency and record
sequence. Each file and part begins with a SEDS-SD format block
(`format=fc,version=2`, schema hash and per-label units; see
[docs/data-pipeline.md](docs/data-pipeline.md) 7.4). Failed/partial writes retain their buffers; shutdown drains the final
short buffer. Large files rotate before 3 GiB without resetting uptime or the
sequence. Storage and rejection counters distinguish buffered records from
successful media flushes.

## Regenerating with STM32CubeMX

Open `FlightComputer26.ioc`, allow CubeMX to update the selected STM32CubeH5
package when desired, and choose **Generate Code** with the CMake toolchain.
The `.ioc` owns the 86,016-byte ThreadX application pool. Board startup,
persistent-variable restoration, resilient optional-SD handling and the
peripheral kernel-clock setup live in preserved `USER CODE` blocks plus
`Core/Src/resilient_storage.c` and `Core/Src/board_rcc_periph.c`; the top-level
CMake project reconnects all board-owned sources, LaunchCore, SEDSNet, the
relocated application image, and hardware HASH after generation.
A peripheral clock newly selected in CubeMX needs its HAL block copied into
`board_rcc_periph.c`; `tests/test_rcc_periph_clock.py` fails until it is.

After every regeneration, run `python3 build.py test --full --release`. The
static regeneration contracts fail if CubeMX drops a protected hook, and the
release/simulator stages catch link-layout, startup, allocator, peripheral,
isolated-CAN, factory-boot, and OTA regressions.

## Tests

```sh
python3 build.py test
python3 build.py test --all --release
python3 build.py test --all --release --ultra-soak
```

Bridge networking is the default and is what qualification uses. Only on Docker
hosts that cannot create bridge interfaces, prefix the command with
`SEDS_FIRMWARE_SIM_DOCKER_NETWORK=host`; the linked GroundStation then needs
permission to bind port 443, or the network stage fails. The linked test requires GroundStation
to label all seven graph nodes, attribute real payload traffic to each board,
and correlate a routed valve command with its returned state ACK.

`--ultra-soak` keeps the normal 16-second full-network test first, then adds a
separate 600,000 ms firmware-time fault/rejoin, command/ACK, and memory-leak
qualification. Commands must execute and return an ACK throughout the soak,
including its final interval.

The full suite builds release factory and OTA artifacts, validates the STM32H523
flash and SRAM regions, runs GoogleTest and Python units, boots the ELF with
simulated IMU/barometer/flash/CAN devices, profiles allocator use, and verifies
linked SEDSNet discovery, time sync, persistent variables, and command/ACK
traffic. The disconnected-CAN stage must observe recoverable H5 TX backpressure
while the telemetry loop advances with zero allocator, panic, startup, or
unexpected queue errors. Hardware behavior and probe limits are declared in
`sim/board.json`.

Simulator images (`SEDS_FIRMWARE_SIM_TEST=ON`) trust a throwaway signing key,
so they live apart from flight builds: `test --all` builds and runs them in
`build/<subdir>-SimTest` (default `build/Debug-SimTest`, or
`build/Release-SimTest` with `--release`; the network bay builds this board in
`build/Release-SimTest`), and `build/Release`/`build/Debug` never hold one.
`build.py` refuses a `SEDS_FIRMWARE_SIM_TEST=1` build into any other folder,
refuses to flash with it set, and refuses to flash or package (factory,
firmware, OTA `.seds`) an image whose CMake cache has
`SEDS_FIRMWARE_SIM_TEST=ON` or whose bytes carry the
`SEDS-SIM-TEST-IMAGE:NEVER-FLASH` marker. `Core/Src/sim_image_marker.c` links
that marker into simulator applications and bootloaders only, so a copied
`.bin` is still caught; flight and bench images carry nothing extra.

Sensor simulation exercises GPIO chip selection, SPI register reads, data-ready
EXTI edges and GPDMA completion through the normal acquisition task; it does not
inject telemetry packets. Required counters reject runs that boot but never
deliver samples or publish IMU/barometer data. DMA completion uses a semaphore
so an interrupt arriving before the task waits is retained. Timeout handling
aborts the old transfer before reusing its buffer; busy retries yield CPU time.

The board's runtime network schema is `config/sedsnet.json`; changes to network
variables or endpoints must update that file and the matching stable C IDs.

SD float logging uses bounded nine-significant-digit formatting, including
non-finite diagnostics. Oversized vectors are rejected and counted in
`g_sd_format_errors` instead of overflowing the caller stack. File-name
collisions use a bounded suffix search, even before network time is available.

## Hardware watchdog

[Board watchdog and autonomous flight recovery](docs/watchdog.md). Build with
`./build.py build --release` (watchdog enabled by default).
Watchdogs are enabled by default and require the matching bootloader.
Use `--no-watchdog` only for a diagnostic build.
A watchdog reset resumes the flight only when the retained checkpoint matches
the live sensors; a refused resume gets no automatic pyro at all, the backup
drogue timer included (decision 2026-12-26; the independent backup altimeter
and the operator's Deploy cover it). The resume check's airframe envelope
(420 m/s, 9 km) must be revisited before a higher-performance vehicle flies.
A power loss in flight can turn automatic deployment back on only by the
barometric rule in docs/watchdog.md, "Cold boot in the air".

## SEDSnet build configuration

Use `python3 build.py build --release --sedsnet-ref dev` for an explicit SEDSnet
`dev` comparison. The same option is accepted by `test` and `flash`.
Use `python3 build.py flash --release --method stm32prog-cli` for a wired factory flash.
Normal builds continue to select `main`. Each branch has its own source cache;
when the network is unavailable the last usable on-disk source is retained.
The selected revision is printed during configure. An explicit CMake source
override remains local and is never fetched or reset.

### zstd payloads: neither sent nor decoded

The FC never compresses SEDSnet payloads, and by default it does not decode
them either: zstd's decoder context needs about 31 KB of RAM, which the H523
does not have. SEDSnet is built with `SEDSNET_ZSTD_WORKSPACE`, so it advertises
zstd decoding (the `PAYLOAD_COMPRESSION` link capability) only after
`seds_init_zstd_workspace` has reserved a decoder context. The FC reserves
none, so peers and relays send it plain payloads. zstd's compressor and
decoder are replaced by stubs (`Core/Src/zstd_compress_stub.c`,
`Core/Src/zstd_decode_stub.c`) that refuse every call; refused decode calls are
counted in `g_zstd_decode_refused`.

A board with the RAM (the 64 MB FC) turns decoding back on with one setting:
build with `python3 build.py build --zstd-decode` (`-DFC_ZSTD_DECODE=ON`;
build.py always passes the setting, so a one-off ON does not stick to later
builds in the same folder). That links zstd's decoder (about 17 KB
of flash; the H523 image still links, but its RAM cannot hold the context) and
makes `telemetry.c` reserve the decoder context before the router starts,
from the SEDSnet heap (size that heap for it); discovery then advertises
decoding. If the reservation fails
the FC runs on without decoding and does not advertise it
(`g_zstd_decode_init_result` holds the result).

### Default TLSF and compact storage

```sh
python3 build.py build --release
```

This selects the latest compatible SEDSnet `main` commit and initializes a 4096-byte,
32-handle arena before the router starts. It uses the existing allocator
pool and leaves ThreadX scheduling unchanged. Compression stays disabled.
Use `--packet-store heap` to disable the arena, including in a previously enabled build cache.
Startup fails cleanly if the reservation does not fit; router retries reuse
the arena. TLSF and compact stores are the defaults; physical hardware qualification remains separate.

The release compact/TLSF factory image links within the existing application partition
with USB enumeration disabled (the default). Flash headroom is extremely small; every
firmware or dependency update must pass the full factory-image link check. This is
build validation, not flight qualification. USB-disabled builds omit stdout-only
allocator/error diagnostics; network error reports and allocator checks remain enabled.
The build does not enlarge the application partition or overwrite reserved update/metadata storage.

`--allocator tlsf` selects the board-owned TLSF allocator for SEDSnet.
ThreadX scheduling and thread stacks retain their existing ownership. The defaults are `tlsf` and `compact`. Use `--allocator threadx --packet-store heap` for an explicit fallback.
TLSF coalesces adjacent free blocks; packet-arena compaction is a separate option.
