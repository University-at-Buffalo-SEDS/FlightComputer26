# LaunchCore 3.0 security model

FlightComputer26 runs the SEDS LaunchCore 3.0 security model (LaunchCore 4.2.0,
`543945e`, signed tag `v4.2.0`, pinned in
`cmake/launchcore_stm32.cmake`): the bootloader checks an Ed25519 signature on
every application image it installs or boots, and trusts only the team signing
key. LaunchCore's own documents describe the model in full:
`docs/security_model.md`, `docs/key_management.md`, `docs/provisioning.md` and
`docs/migration.md` in the pinned checkout
(`build/<subdir>/_deps/sedslaunchcore-src/`).

## What the bootloader checks

- **Signing bootloader** (flight, the default build): the image header must
  be signed by a built-in key; CRC-32, SHA-256 and the signature of the slot
  are checked on every boot (`LAUNCHCORE_VERIFY_AT_BOOT`), and a slot that
  fails is not run.
- **No-sign bootloader** (bench, `--no-sign`): checks CRC-32 and SHA-256 but
  no signature, and runs signed (flight) and unsigned images alike, so bench
  boards can use the release artifacts. Never fly it.
- `strings` on the bootloader binary tells them apart:
  `LAUNCHCORE-SIGNING-ED25519` or `LAUNCHCORE-NO-SIGN-BENCH-BUILD`.

Verifier: the compact verifier (TweetNaCl, `LAUNCHCORE_ED25519_BACKEND=compact`): about 6 KiB instead of Monocypher's 11 KiB so the bootloader keeps its 16 KiB region, at about 0.35-0.5 s per check on the H523 (paid on every boot by verify-at-boot). Hashing hardware: the bootloader computes CRC-32 on the H523 CRC unit (`crc32_stm32.c`) and SHA-256 on its HASH peripheral (`sha256_stm32_hal.c`), and is built with `-Oz -flto` in every configuration.

## Team key

`keys/seds-signing.pub` is a copy of LaunchCore's `keys/seds-signing.pub`
(the same file in every board repository): key id `0x8c831a93`, fingerprint
`SHA256:931a838c8477e3bccb9dcf49d8ff39c3`. Every signing bootloader is built
with it (`LAUNCHCORE_SIGNING_PUBLIC_KEYS`), and `tests/test_launchcore_security.py`
checks its key id. The encrypted private key is not copied into this
repository: images are signed with `keys/seds-signing.lckey` of the pinned
LaunchCore checkout, or the file given with `--key-file`. Only the passphrase
is secret; see LaunchCore's `docs/key_management.md`.

## Building

```sh
./build.py build --release                   # flight: signing bootloader, signed image (asks for the passphrase)
./build.py build --release --ground-test     # ground-test image, signed the same way
./build.py build --release --no-sign         # bench: no-sign bootloader, unsigned image
./build.py release factory nosign            # legacy token form of the bench build
./build.py test --all --release              # simulator qualification (throwaway key)
```

- **Flight** (default): CMake builds the signing bootloader and packages the
  application unsigned; `build.py` then signs the image with
  `tools/launchcore_sign.py image` and rebuilds the factory image from it.
  The passphrase comes from `--passphrase-fd N`, `--passphrase-file F`
  (mode 600), `LAUNCHCORE_KEY_PASSPHRASE_FD`/`_FILE`, the OS password store
  (`tools/launchcore_keys.py remember --key-file <lckey>` in the LaunchCore
  checkout; `--no-keyring` ignores it) or the terminal prompt. The OTA
  `.seds` file is made from the signed image.
- **Python packages for signing**: LaunchCore's key and signing tools need
  `cryptography`, `argon2-cffi` and `keyring`. On first use they create a venv
  in this repository's `.venv` (git-ignored; `uv` when installed, else
  `python3 -m venv`), install LaunchCore's pinned `tools/requirements.txt`
  there and reuse it for every build tree. `LAUNCHCORE_VENV=DIR` puts it
  elsewhere. If uv's cache is not writable (a `~/.cache/uv` once created with
  `sudo`), the install retries without the cache and then with pip; fix the
  cache with `sudo chown -R "$USER" ~/.cache/uv` or `uv cache clean`.
- **Bench** (`--no-sign`): no-sign bootloader, image labelled unsigned
  (`mkimage.py --no-sign`). Bench boards run signed flight images too.
- **Simulator** (`build.py test --all`, and peers built by the network bay):
  `SEDS_FIRMWARE_SIM_TEST=1` builds trust a throwaway key that CMake creates in
  the build tree (`build/<subdir>-SimTest/launchcore-test-key/`), and the
  image is signed with it, so qualification exercises the signing bootloader
  without the team passphrase. CMake refuses that key outside simulator builds.
  `build.py` builds simulator images only into `build/*-SimTest` folders and
  never flashes or packages one outside them: it checks the CMake cache and
  the `SEDS-SIM-TEST-IMAGE:NEVER-FLASH` marker that simulator applications and
  bootloaders (only) carry, so a copied simulator `.bin` is refused too.
  The simulator models no HASH peripheral, so simulator builds give the
  bootloader the software SHA-256 (flight and bench bootloaders use HASH),
  and `sim/board.json` gives the factory boot 3000 ms of virtual time for
  hashing the whole image in software.

`cmake/launchcore_signing.py` holds this logic (the same file in every board
repository).

## Flash layout

| Region | LaunchCore 2.x | LaunchCore 3.0 |
| --- | --- | --- |
| Bootloader | `0x08000000, 16 KiB` | `unchanged` |
| Slot A (header 0x400) | `0x08004000, 456 KiB` | `unchanged` |
| Delta | `0x08076000, 8 KiB` | `unchanged` |
| Metadata 0/1 | `0x08078000 / 0x0807A000` | `unchanged` |
| Persistent store | `0x0807C000, 16 KiB` | `unchanged` |

The layout is unchanged: the signing bootloader fits the existing 16 KiB region (1.3 KiB spare), so FC images and the flash layout stay compatible with existing tooling. `tests/test_launchcore_security.py` checks that `Bootloader/board_config.h`, the linker scripts, the CMake addresses and `sim/board.json` agree.

## Sizes (Release)

| | Before (LaunchCore 2.x, `a2f9369`) | After (3.0) |
| --- | --- | --- |
| Bootloader | 8,556 B of 16,384 (52.2 %) | 15,060 B of 16,384 (91.9 %, 1,324 B spare) |
| Application, flight | 452,604 B of 465,920 (13,316 B free) | 452,620 B (13,300 B free, +16 B) |
| Application, ground test | 458,820 B of 465,920 (7,100 B free) | 458,836 B (7,084 B free, +16 B) |

The application grows by 16 B. It keeps the software CRC-32 on purpose: it checks only small metadata and persistent records (the bootloader verifies images on the CRC unit), and the CRC-unit backend measured +560 B of the FC's tight application flash.

## LaunchCore 4: one bootloader

LaunchCore 4.0.0 makes two bootloader copies the default; the FC opts out with
`LAUNCHCORE_BOOTLOADER_COPIES 0` in `Bootloader/board_launchcore_config.h`,
which the bootloader and the application both include
(`LAUNCHCORE_CONFIG_FILE`). Two copies need a first-stage sector that is never
updated plus two copies of the 15,588 B signing bootloader, about 40 KiB
instead of the 16 KiB region, and the application slot has 14,284 B free. The
flash layout above therefore stays as it is.

With 4.0.0 the same header set `LAUNCHCORE_BOOTLOADER_VERSION 2` (3 since
4.1.0, below). Boards flashed before LaunchCore 4 run version 1 (LaunchCore's
default, never set here before), so a bundle with the new bootloader would be
taken. The FC application has the delta OTA receiver, which carries
application images only: the new bootloader reaches a board through a wired
factory flash.

With 3.4.0, 3.5.0 and 4.0.0 nothing else changes for the FC (no thermal
driver, no recovery link, no first stage). The Release build is byte-identical
to the 3.3.0 one except the version constant in the bootloader (bootloader
15,588 B of 16,384, 796 B spare; application 451,636 B of 465,920).

## Provisioning

The FC bootloader has no recovery link: LaunchCore 2.x already built it without
LCRP (only LaunchCore's empty default `launchcore_recovery_run()` is linked, so
there was nothing to drop to make room), and it cannot receive provisioning
records. No provisioning region was added. SEDSnet cryptography is disabled in
this firmware and no end-to-end key is compiled in. Follow-up: provisioning
here would need an LCRP transport and ~3 KiB more bootloader than the 16 KiB
region has left (1.3 KiB), so it would also need a 24-32 KiB region.

## Factory flash, adoption and recovery (LaunchCore 3.0.0)

On 2026-11-30 a DAQ factory flash left the board in the bootloader: the factory
image's sequence-1 metadata record in metadata0 lost to a sequence-174 record
an older firmware had left in metadata1, which named the previous image, so
the bootloader rejected Slot A. Three changes, on every LaunchCore board:

- **A factory flash erases both metadata pages** (0x08078000 and 0x0807A000,
  8 KiB sectors, bank 2 60-61) every time, and the persistent store (0x0807C000,
  16 KiB, 62-63) unless it is kept. The FC's `build.py` writes erased (0xFF) blocks over these regions before the factory image and passes their sectors to STM32_Programmer_CLI `-e`; `--keep-settings` keeps the store. The factory image
  itself also covers both metadata pages, metadata1 as 0xFF
  (`mkfactory.py --metadata1-base/--metadata-size`), so any programmer that
  writes it clears a stale record. The erase ranges come from
  `Bootloader/board_config.h` through `cmake/launchcore_flash_layout.py`
  (LaunchCore's `tools/launchcore_flash_layout.py`, the same file in every
  board). An application-only flash (`--image firmware`) erases no metadata.
- **The bootloader adopts a newly flashed image.** If Slot A holds an image
  whose SHA-256 differs from the one the newest metadata record names (an SWD
  application-only flash, or a factory flash over an old record), and the
  image passes every boot check (header, slot, CRC-32, SHA-256, and the
  Ed25519 signature by the team key on a signing bootloader), the bootloader
  writes a new record that makes it the **pending** trial image. The
  application's confirm completes it as after an OTA; an image that never
  confirms is rejected after 3 boots and is not adopted again. Unsigned,
  foreign-key or corrupt images are never adopted: the slot is rejected and
  the board stays in the bootloader; re-flashing the previous signed image
  (or any other signed one) over SWD brings it back as a pending trial.
  Blank metadata is not adopted from.
- **The bootloader's `HAL_GetTick()` is a real millisecond clock** (DWT cycle
  counter). It advanced once per call before, so the HAL's 1 ms ICACHE wait
  timed out after two polls and its 1 s flash wait after about a thousand;
  a metadata commit could then report an erase failure after erasing the page.
  That is why the DAQ's metadata0 read back blank. Nothing was lost (the
  other page holds the previous record), but the bootloader could not commit.
- **Size:** the Release flight bootloader (signing, compact Ed25519, HASH peripheral) is 15,500 B of 16,384 (94.6 %, 884 B spare; was 15,060 B with 1,324 B spare); the simulator build (software SHA-256) is 15,384 B (was 14,960 B).
- **Recovery:** when nothing can boot, it has no recovery link; it stays in the bootloader (it never returns from `main()` into the startup idle loop any more), feeds the watchdog so a running IWDG does not turn the fault into a reset loop that rewrites metadata on every boot, and keeps its pins in their reset state. There is no status LED in the bootloader. Reflash over SWD (or the ROM DFU loader with BOOT0). LaunchCore does not jump into the ROM bootloader itself: that loader drives communication pins (USART, FDCAN, SPI, I2C, USB) that a flight board may also wire to outputs.

## LaunchCore 4.1.0: flash ECC in the bootloader, version 3

LaunchCore 4.1.0 (`ae6c7b2`) changes the bootloader only. A power loss while a
flash word is programmed (a metadata commit, which also holds the trial-boot
counter, or a staged image) can leave a word whose ECC fails. Reading it
raised an NMI, and the startup file's handler looped forever, so the board
hung on every boot (a DAQ, 2026-09-22, torn metadata page). The 4.1.0
bootloader reads every boot-flow word inside LaunchCore's read guard: a double
error makes that read damaged content (the other metadata page, the other
slot, a rejected staged image), and LaunchCore's `NMI_Handler` returns for it;
any other NMI resets. Metadata that the storage driver cannot read now means
recovery instead of a boot from an uninitialised record. LaunchCore picks the
STM32H5 (`FLASH_ECCDETR`/`FLASH_ECCCORR`) registers by part; the board sets
nothing. `Bootloader/startup.c` has its own core-exception table; its NMI
entry now points at LaunchCore's `NMI_Handler` (it was `halt`, so the handler
was dropped and the bootloader still hung). The application's NMI handling is
unchanged. LaunchCore's `docs/flash_ecc.md` lists the limits.

`LAUNCHCORE_BOOTLOADER_VERSION` is 3 (4.0.0 builds report 2). The new
bootloader reaches a board through a wired factory flash only; the delta OTA
carries application images. Release sizes with 4.1.0: signing bootloader
16,076 B of 16,384 (308 B spare; 4.0.0: 15,588 B), application 455,452 B of
465,920. The Debug bootloader is 16,168 B, 216 B spare: a bootloader change
of a few hundred bytes overflows the 16 KiB region in Debug first.

## Hardware checks before flight (HITL)

- [ ] Wired factory flash (`./build.py flash --release`, STM32CubeProgrammer over SWD): the layout is unchanged, but a 2.x bootloader runs no 3.0 checks and a 3.0 signing bootloader refuses the old unsigned images, so bootloader and signed image go on together.
- [ ] `strings` on the flashed bootloader binary shows `LAUNCHCORE-SIGNING-ED25519`.
- [ ] Signed boot: the team-key-signed factory image boots and confirms; boot is about 0.4-0.6 s slower (compact Ed25519 verify plus CRC unit and HASH over the image). Check that this is acceptable for pad power-up and in-flight brown-out resets.
- [ ] Unsigned image refused: an app-only flash of a `--no-sign` (or test-key) image at `0x08004000` does not run; the board stays in the bootloader. Re-flash the signed image afterwards.
- [ ] OTA: a delta `.seds` built from two signed images installs over the network and the new image boots and confirms.
- [ ] Rollback: an OTA image that never confirms is rejected after the boot attempts and the previous signed image runs again.
- [ ] Watchdog: the compact verify takes ~0.5 s with interrupts enabled and no IWDG feed during the check; confirm the IWDG option bytes are in software mode (IWDG_SW) so a reset cannot leave a running watchdog behind.
- [ ] Bench boards: a `--no-sign` bootloader runs the signed release image.
- [ ] Factory flash over stale metadata: on a board that has run an older image (both metadata pages valid), `./build.py flash --release` erases 0x08078000-0x0807FFFF (both metadata pages and the store) as printed, and the new image boots and confirms. Read back: metadata0 holds a sequence-1 record with the new image's hash and Slot A CONFIRMED; metadata1 is blank (`tools/metadata_decode.py` in the LaunchCore checkout, or `STM32_Programmer_CLI -r32 0x08078000 0x40`). The same with `--keep-settings` (metadata still erased, store kept).
- [ ] Adoption: with the board running a confirmed signed image, write a *different* team-signed packaged image to Slot A only (`STM32_Programmer_CLI -c port=SWD -w <Board>.launchcore.img 0x08004000 -v -rst`, no erase of the metadata). It boots; metadata shows Slot A PENDING with the new hash and boot_attempts 1, then CONFIRMED once the application confirms. Repeat with an unsigned (`--no-sign`) image: it does not run, Slot A is marked BAD, the board stays in the bootloader; re-flash the signed image and it is adopted again (PENDING, then CONFIRMED).
- [ ] Recovery hold: with no valid image (e.g. the unsigned image above), the board stays in the bootloader for minutes without resetting; the metadata sequence does not climb across power cycles.
- [ ] LaunchCore 4.1.0 bootloader (version 3): after the wired factory flash the board boots and confirms the signed image. On a spare board only (never a flight board), a torn metadata word (power cut during a metadata commit, or a word program stopped halfway over SWD) does not hang the bootloader: it boots the image the other metadata page names (LaunchCore `docs/flash_ecc.md`, bench check).
