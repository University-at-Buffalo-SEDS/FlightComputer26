# LaunchCore 3.0 security model

FlightComputer26 runs the SEDS LaunchCore 3.0 security model (LaunchCore
`4d11fbd`, pinned in `cmake/launchcore_stm32.cmake`): the bootloader checks an Ed25519
signature on every application image it installs or boots, and trusts only
the team signing key. LaunchCore's own documents describe the model in full:
`docs/security_model.md`, `docs/key_management.md`, `docs/provisioning.md`
and `docs/migration.md` in the pinned checkout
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
  the build tree (`build/<subdir>/launchcore-test-key/`), and the image is
  signed with it, so qualification exercises the signing bootloader without
  the team passphrase. CMake refuses that key outside simulator builds.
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

## Provisioning

The FC bootloader has no recovery link: LaunchCore 2.x already built it without
LCRP (only LaunchCore's empty default `launchcore_recovery_run()` is linked, so
there was nothing to drop to make room), and it cannot receive provisioning
records. No provisioning region was added. SEDSnet cryptography is disabled in
this firmware and no end-to-end key is compiled in. Follow-up: provisioning
here would need an LCRP transport and ~3 KiB more bootloader than the 16 KiB
region has left (1.3 KiB), so it would also need a 24-32 KiB region.

## Hardware checks before flight (HITL)

- [ ] Wired factory flash (`./build.py flash --release`, STM32CubeProgrammer over SWD): the layout is unchanged, but a 2.x bootloader runs no 3.0 checks and a 3.0 signing bootloader refuses the old unsigned images, so bootloader and signed image go on together.
- [ ] `strings` on the flashed bootloader binary shows `LAUNCHCORE-SIGNING-ED25519`.
- [ ] Signed boot: the team-key-signed factory image boots and confirms; boot is about 0.4-0.6 s slower (compact Ed25519 verify plus CRC unit and HASH over the image). Check that this is acceptable for pad power-up and in-flight brown-out resets.
- [ ] Unsigned image refused: an app-only flash of a `--no-sign` (or test-key) image at `0x08004000` does not run; the board stays in the bootloader. Re-flash the signed image afterwards.
- [ ] OTA: a delta `.seds` built from two signed images installs over the network and the new image boots and confirms.
- [ ] Rollback: an OTA image that never confirms is rejected after the boot attempts and the previous signed image runs again.
- [ ] Watchdog: the compact verify takes ~0.5 s with interrupts enabled and no IWDG feed during the check; confirm the IWDG option bytes are in software mode (IWDG_SW) so a reset cannot leave a running watchdog behind.
- [ ] Bench boards: a `--no-sign` bootloader runs the signed release image.
