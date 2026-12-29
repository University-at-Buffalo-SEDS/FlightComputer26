#!/usr/bin/env python3

"""
This script is used to streamline building
the UB SEDS 2026 Flight Computer executable.

Prerequisites:  Python >= 3.11
                CMake >= 3.22
                GCC ARM EABI >= 13.3.1

Usage:  `python build.py [PRESET] [OPTIONS]`

PRESET: debug   - default, with debug symbols (O0 or Og)
	release	- strips debug symbols (O3 or O3 + LTO)

OPTIONS: (option not specified -> opposite is true)

	flash-dfu       Download executable to eabi target.
                        Prereq: dfu-utils.

        flash-st        Alternative to flash-dfu over STLink.
                        Prereq: STM32_Programmer_CLI over SWD.

        flash-stlink    Flash with the open-source st-flash utility.

        factory         Build bootloader + packaged firmware (default).
        bootloader      Build only the bootloader.
        firmware        Build only the packaged Slot A firmware.
        ota             Build a delta .seds from the previous package when it
                        fits; otherwise emit a full image for wired recovery.`

        nosign          Bench build: no-sign LaunchCore bootloader and an
                        unsigned image (the bootloader also runs signed
                        flight images). Default: signing bootloader trusting
                        keys/seds-signing.pub; the image is signed with the
                        team key file (passphrase prompt, OS password store,
                        or LAUNCHCORE_KEY_PASSPHRASE_FD/_FILE).

        stlink          Open STLink connection and exit.
                        Prereq: Debug.

        notelemetry     Disable telemetry and message handling.
                        Output logs to stdout (unless nousb).
                        Default option for Debug.

        clean           Cleans build folder for specified preset.
                        This option has highest precedence.

        fullcmd         Expect full 4-byte commands in handler.
                        Otherwise expect 1-byte codes.

        configure       Configure for specified preset and exit.

        nogps           No external GPS device. Rely on Barometer
                        during descent. True if notelemetry.

        nosd            No on-board SD card. True if notelemetry.

        asm             Generate assembly for specified options.

        bench           Compile with project-wide benchmarks.

        userflags       Use flags in CMakeLists for building.
                        Debug: O0 -> Og. Release: += LTO.

        sensortest      Run synchronous (polling) sensor tests.
                        Prereq: notelemetry.

        nousb           Do not assume correctly enumerating USB.
                        Prereq: notelemetry

        gmath           Report file and line for failures of math
                        functions using underlying API's status.

        lunatic         Bypass flight state checks when executing
                        mission-crtitical commands. For testing.

        simulation      Swap user config to simulation one with
                        adjusted thesholds.

        manualconfirm   Prompt the user to confirm critical actions
                        within a specified timeout. Recommended.

        exspinlock      For linked libraries, use wakeyield spinlock
                        instead of TX mutex. Experimental.

        alloctest       Test exported allocator in Core/Src/fchooks.c.
"""

from __future__ import annotations

import sys
import argparse
import io
import os
import re
import time
import socket
import shutil
import subprocess
import importlib.util
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "cmake"))
import launchcore_signing  # noqa: E402  (cmake/launchcore_signing.py)
import launchcore_flash_layout  # noqa: E402  (cmake/launchcore_flash_layout.py, LaunchCore's tools copy)


# Defaults
import stat


# Internal implementation of `build.py clean`; no separate cleanup command.
def format_reclaimed(size: int) -> str:
    amount = float(size)
    for unit in ('B', 'KiB', 'MiB', 'GiB', 'TiB'):
        if amount < 1024 or unit == 'TiB':
            return f'{size} B' if unit == 'B' else f'{amount:.2f} {unit}'
        amount /= 1024

def clean_generated(build_root: Path, target: Path) -> tuple[list[Path], int]:
    build_root = Path(os.path.abspath(build_root))
    repo_root = build_root.parent
    target = Path(os.path.abspath(target))
    try:
        target.relative_to(build_root)
    except ValueError as error:
        raise ValueError(f'Refusing to clean outside the build directory: {target}') from error
    crc_root = repo_root / 'third_party' / 'embedded-crc32fast'
    candidates = [target, crc_root / 'target', crc_root / 'Cargo.lock']
    # Validate every ancestor before removing anything. Never follow a generated
    # directory (or a third_party parent) symlink into unrelated source/artifacts.
    for path in candidates:
        relative = path.relative_to(repo_root)
        current = repo_root
        for part in relative.parts:
            current /= part
            if current.is_symlink():
                raise ValueError(f'Refusing to clean through a symbolic link: {current}')
    present = [path for path in candidates if path.exists()]
    inodes = {}
    for path in present:
        files = (Path(folder) / name for folder, _, names in os.walk(path)
                 for name in names) if path.is_dir() else [path]
        for file in files:
            info = file.lstat()
            if not stat.S_ISREG(info.st_mode):
                continue
            key = (info.st_dev, info.st_ino)
            previous = inodes.get(key, (info, 0))
            inodes[key] = (info, previous[1] + 1)
    # Hard links only free storage when all links are removed. APFS clones and
    # snapshots can retain blocks, so the displayed total is an estimate.
    reclaimed = sum(getattr(info, 'st_blocks', None) * 512
                    if hasattr(info, 'st_blocks') else info.st_size
                    for info, count in inodes.values() if count >= info.st_nlink)
    for path in present:
        if path.is_dir():
            shutil.rmtree(path)
        else:
            path.unlink()
    return present, reclaimed


DEFAULT_PRESET  = "Debug"

# Simulator test images (SEDS_FIRMWARE_SIM_TEST=ON) trust a throwaway signing
# key and carry simulator probes. They are built only into build/*-SimTest
# folders, and flash/package refuse them: by the CMake cache, and by this
# marker string, which Core/Src/sim_image_marker.c links into simulator
# applications and bootloaders only (so a copied .bin is still caught).
SIM_TEST_SUFFIX         = "-SimTest"
SIM_TEST_IMAGE_MARKER   = b"SEDS-SIM-TEST-IMAGE:NEVER-FLASH"

# Configuration
ALL_PRESETS     = {"debug" : "Debug", "release" : "Release"}
ALL_OPTIONS     = { "no-watchdog", "allocator-tlsf", "packet-store-compact", "sedsnet-dev",     "watchdog",     "flash-dfu",
                        "flash-st",
                        "flash-stlink",
                        "stlink",
                        "notelemetry", 
                        "groundtest",
                        "groundthrust",
                        "clean",
                        "fullcmd",
                        "configure",
                        "nogps",
                        "nosd",
                        "asm",
                        "bench",
                        "userflags",
                        "sensortest",
                        "nousb",
                        "gmath",
                        "lunatic",
                        "simulation",
                        "manualconfirm",
                        "exspinlock",
                        "alloctest",
                        "fakestation",
                        "zstddecode",
                        "factory",
                        "keep-settings",
                        "bootloader",
                        "firmware",
                        "ota",
                        "nosign",
                }

# Repo constants
PROJECT         = Path(__file__).parent.resolve()
BUILDDIR        = PROJECT / "build"
FIRMWARE_NAME   = "FlightComputer26"
BIN             = "FlightComputer26.bin"
ELF             = "FlightComputer26.elf"
FC_ADDR         = "0x08000000"
APP_ADDR        = "0x08004000"  # BOARD_SLOT_A_BASE (Bootloader/board_config.h)
DEBUG_HOST      = "127.0.0.1"
DEBUG_PORT      = 4242
STM32_PROG_CLI  = "STM32_Programmer_CLI"



_COLORS = {"ok": "32", "warn": "33", "err": "31", "run": "36", "info": "34"}


def _use_color() -> bool:
    """ANSI colour on a terminal; off when piped, with NO_COLOR or TERM=dumb."""
    return sys.stdout.isatty() and "NO_COLOR" not in os.environ and os.environ.get("TERM") != "dumb"


# Progress lines a tool prints one per update ("120/254 pages written",
# "-> Flash page at 0x8001000 erased", "Download [==  ]  42%"): on a
# terminal they overwrite each other on one line.
_PROGRESS_RE = re.compile(
    r"^\s*(\d+\s*/\s*\d+\b.*\b(pages?|bytes|written|erased|sectors?)\b.*"
    r"|->\s*Flash page at 0x[0-9A-Fa-f]+ erased.*"
    r"|.*\b\d{1,3}(\.\d+)?\s*%\s*)$")


def _run_streamed(cmd, cwd=None, env=None) -> int:
    """Run cmd and copy its output to the terminal, rewriting progress lines
    in place (carriage return) instead of one line per update."""
    proc = subprocess.Popen(cmd, cwd=str(cwd) if cwd else None, env=env,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, bufsize=0)
    assert proc.stdout is not None
    out = sys.stdout
    in_progress = False
    buf = ""

    def emit(line: str, final: bool) -> None:
        nonlocal in_progress
        if _PROGRESS_RE.match(line):
            out.write("\r\033[K" + line.rstrip())
            in_progress = True
        elif line.strip() or final:
            if in_progress:
                out.write("\n")
                in_progress = False
            out.write(line.rstrip() + "\n")
        out.flush()

    while True:
        chunk = proc.stdout.read(4096)
        if not chunk:
            break
        buf += chunk.decode("utf-8", "replace")
        parts = re.split(r"\r\n|\r|\n", buf)
        buf = parts.pop()
        for line in parts:
            emit(line, False)
    if buf:
        emit(buf, True)
    if in_progress:
        out.write("\n")
        out.flush()
    return proc.wait()


# st-flash SWD clock. Its default is 1.8 MHz; ST-Link V2 runs 4 MHz (V3 up to
# 24 MHz). Lower it with ST_FLASH_FREQ_KHZ=1800 for a long or noisy SWD cable.
ST_FLASH_FREQ_KHZ = int(os.environ.get("ST_FLASH_FREQ_KHZ", "4000"))


def _st_flash_freq(cmd: list) -> list:
    """cmd with --freq after the st-flash executable (if not already given)."""
    if cmd and Path(str(cmd[0])).name == "st-flash" and "--freq" not in cmd:
        return [cmd[0], "--freq", str(ST_FLASH_FREQ_KHZ), *cmd[1:]]
    return list(cmd)

def run(cmd: list[str], *, pipeline: bool = False):
        try:
                if pipeline:
                        proc = subprocess.run(
                                cmd,
                                check=True,
                                stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE,
                                text=True
                        )
                        return proc
                elif sys.stdout.isatty():
                        code = _run_streamed(cmd)
                        if code:
                                raise subprocess.CalledProcessError(code, cmd)
                        return None
                else:
                        subprocess.run(cmd, check=True)
                        return None

        except Exception as e:
                sys.exit(f"Command failed: {e}")


def require_tool(name: str) -> str:
        path = shutil.which(name)

        if path is None:
                sys.exit(f"Required tool not found in PATH: {name}")

        return path


def parse(argv: list[str]):
        preset = DEFAULT_PRESET
        options = {opt: False for opt in ALL_OPTIONS}
        options["allocator-tlsf"] = True
        options["packet-store-compact"] = True

        for a in argv:
                arg = "watchdog" if a.lower() == "--watchdog" else a.lower()

                if arg in ALL_PRESETS:
                        preset = ALL_PRESETS[arg]
                        continue
                
                if arg in ALL_OPTIONS:
                        options[arg] = True
                        continue

                sys.exit(f"Unrecognized option: {a}")

        images = [name for name in ("factory", "bootloader", "firmware", "ota")
                  if options[name]]
        if len(images) > 1:
                sys.exit(f"Select only one image type, not: {', '.join(images)}")
        options["image"] = images[0] if images else "factory"
        return preset, options


def board_macro_optional(suffix: str) -> int | None:
        text = (PROJECT / "Bootloader" / "board_config.h").read_text(encoding="utf-8")
        matches = re.findall(
                rf"(?m)^#define\s+[A-Za-z0-9_]*{re.escape(suffix)}\s+"
                rf"(0x[0-9A-Fa-f]+|[0-9]+)u?\s*$", text
        )
        if len(matches) > 1:
                sys.exit(f"Expected at most one BSP macro ending in {suffix}")
        return int(matches[0], 0) if matches else None


def detect_ota_layout() -> tuple[str, int]:
        storage = "\n".join(
                source.read_text(encoding="utf-8", errors="replace")
                for source in sorted((PROJECT / "Bootloader").glob("*.c"))
        )
        delta_size = board_macro_optional("DELTA_SIZE")
        slot_b_size = board_macro_optional("SLOT_B_SIZE")
        staging_size = board_macro_optional("APP_STAGING_SIZE")
        slot_b_is_delta = re.search(
                r"\.slot_b_is_delta\s*=\s*true\b", storage
        ) is not None
        if delta_size:
                return "delta", delta_size
        if slot_b_size:
                return ("delta" if slot_b_is_delta else "ab"), slot_b_size
        if staging_size:
                return "staging", staging_size
        return "recovery", 0


def signing_plan(options: dict) -> "launchcore_signing.SigningPlan":
        """LaunchCore signing for this build (cmake/launchcore_signing.py).
        Read at build time: `test --all` sets SEDS_FIRMWARE_SIM_TEST late."""
        args = options.get("signing-args") or argparse.Namespace(no_sign=options.get("nosign", False))
        try:
                return launchcore_signing.plan_from_args(args)
        except ValueError as error:
                sys.exit(str(error))


def configure(buildir: Path, preset: str, options: dict):
        buildir.mkdir(parents=True, exist_ok=True)
        signing = signing_plan(options)
        print(f"LaunchCore signing: {signing.describe()}")

        # Defaults for IREC 2026 (except compilation flags)
        # Debug preset will forcefully disable telemetry
        # and things that depend on it.
        telem           = "-DENABLE_TELEMETRY=ON"
        compat          = "-DTELEMETRY_COMPAT=ON"
        gps             = "-DEXTERNAL_GPS=ON"
        sd              = "-DONBOARD_SD=ON"
        bench           = "-DFC_BENCH=OFF"
        # Release images must always use the project's LTO/size flags. Keeping
        # this opt-in made peer builds silently omit -flto and overflow the
        # LaunchCore application slot even though direct release builds fit.
        flags           = ("-DCUSTOM_FLAGS=ON" if preset == "Release"
                           else "-DCUSTOM_FLAGS=OFF")
        sensortest      = "-DSENSOR_TESTS=OFF"
        # USB CDC is a bench/debug transport. Production telemetry uses CAN and
        # the RF link, so release builds keep the USB stack dormant unless a
        # future explicit option enables it. This also preserves scarce flash
        # and runtime memory on the H523 application slot.
        usb             = ("-DUSB_ENUM=OFF" if preset == "Release"
                           else "-DUSB_ENUM=ON")
        mathdbg         = "-DDEBUG_MATH=OFF"
        lunatic         = "-DIGNORE_STATES=OFF"
        simul           = "-DSWAP_CONFIG=OFF"
        manualconfirm   = "-DMANUAL_CONFIRM=OFF"
        exspin          = "-DEXPORT_SPINLOCK=OFF"
        alloctest       = "-DALLOC_TEST=OFF"
        fakestation     = "-DFAKESTATION=OFF"

        if options["notelemetry"] or preset == "Debug":
                telem = "-DENABLE_TELEMETRY=OFF"
                gps = "-DEXTERNAL_GPS=OFF"

                if options["sensortest"]:
                        sensortest = "-DSENSOR_TESTS=ON"
                if options["fakestation"]:
                        fakestation = "-DFAKESTATION=ON"
        else:
                if options["nogps"]:
                        gps = "-DEXTERNAL_GPS=OFF"
                if options["alloctest"]:
                        alloctest = "-DALLOC_TEST=ON"

        if options["nousb"]:
                        usb = "-DUSB_ENUM=OFF"

        if options["nosd"]:
                        sd = "-DONBOARD_SD=OFF"

        if options["fullcmd"]:
                compat = "-DTELEMETRY_COMPAT=OFF"

        if options["bench"]:
                bench = "-DFC_BENCH=ON"

        if options["gmath"]:
                mathdbg = "-DDEBUG_MATH=ON"

        if options["userflags"]:
                flags = "-DCUSTOM_FLAGS=ON"

        if options["lunatic"]:
                lunatic = "-DIGNORE_STATES=ON"

        if options["simulation"]:
                simul = "-DSWAP_CONFIG=ON"

        if options["manualconfirm"]:
                manualconfirm   = "-DMANUAL_CONFIRM=ON"

        if options["exspinlock"]:
                exspin = "-DEXPORT_SPINLOCK=ON"

        cmake_args = [
                "cmake",
                f"-DCMAKE_BUILD_TYPE={preset}",
                "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON",
                "-DCMAKE_TOOLCHAIN_FILE=" + str(options.get("toolchain") or PROJECT / "cmake/gcc-arm-none-eabi.cmake"),
                telem,
                "-DSEDSNET_GIT_REF=" + (options.get("sedsnet-ref") or ("dev" if options["sedsnet-dev"] else "main")),
                # Always explicit: a cached ON from a one-off configure must not
                # silently pin later normal builds to a stale on-disk SDK.
                "-DSEDSNET_OFFLINE=" + ("ON" if options.get("sedsnet-offline") else "OFF"),
                "-DTELEMETRY_USE_TLSF=" + ("ON" if options.get("allocator-tlsf") else "OFF"),
                "-DSEDSNET_COMPACT_PACKET_STORE=" + ("ON" if options["packet-store-compact"] else "OFF"),
                "-DSEDSNET_COMPACT_PACKET_COMPRESSION=OFF",
                "-DENABLE_BOARD_WATCHDOG=" + ("OFF" if options.get("no-watchdog") else "ON"),
                "-DSEDS_FIRMWARE_SIM_TEST=" + ("ON" if os.environ.get("SEDS_FIRMWARE_SIM_TEST") == "1" else "OFF"),
                compat,
                gps,
                sd,
                bench,
                flags,
                sensortest,
                usb,
                mathdbg,
                lunatic,
                simul,
                manualconfirm,
                exspin,
                alloctest,
                fakestation,
                # Always explicit: a ground-test configure must never leave a
                # cached ON behind for a later flight build in the same folder.
                "-DINTEGRATED_GROUND_TEST=" + ("ON" if options.get("groundtest") or options.get("groundthrust") else "OFF"),
                # Always explicit: a one-off decode configure must not stick to
                # later builds of an H523 image in the same folder.
                "-DFC_ZSTD_DECODE=" + ("ON" if options.get("zstddecode") else "OFF"),
                *signing.cmake_args(PROJECT),
                "-S", str(PROJECT),
                "-B", str(buildir),
                "-G", options.get("generator") or "Ninja",
        ]

        run(cmake_args)


def build(buildir: Path, target: str):
        run([
                "cmake",
                "--build",
                str(buildir),
                "--target", target,
                "--parallel"
        ])


def objcopy(buildir: Path, elf_name: str) -> Path:
        elf_path = buildir / elf_name
        bin_path = elf_path.with_suffix(".bin")

        if not elf_path.exists():
                sys.exit(f"Expected ELF at {elf_path}")

        run([
                "arm-none-eabi-objcopy",
                "-O", "binary",
                str(elf_path),
                str(bin_path),
        ])

        return bin_path


def _cache_value(cache: Path, key: str) -> str | None:
    if not cache.exists():
        return None
    prefix = f"{key}:"
    for line in cache.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith(prefix) and "=" in line:
            return line.split("=", 1)[1].strip()
    return None


def is_sim_test_dir(buildir: Path) -> bool:
        return buildir.name.endswith(SIM_TEST_SUFFIX)


def sim_test_reason(image: Path, buildir: Path | None = None) -> str | None:
        """Why image is a simulator test image, or None for a flight/bench one."""
        if buildir is not None:
                try:
                        cached = _cache_value(buildir / "CMakeCache.txt", "SEDS_FIRMWARE_SIM_TEST")
                except FileNotFoundError:
                        cached = None
                if cached is not None and cached.upper() in ("ON", "1", "TRUE", "YES", "Y"):
                        return f"{buildir} is configured with SEDS_FIRMWARE_SIM_TEST=ON"
        try:
                data = image.read_bytes()
        except FileNotFoundError:
                return None
        if SIM_TEST_IMAGE_MARKER in data:
                return f"{image.name} carries the simulator marker {SIM_TEST_IMAGE_MARKER.decode()}"
        return None


def refuse_sim_test_image(image: Path, buildir: Path | None, action: str) -> None:
        reason = sim_test_reason(image, buildir)
        if reason:
                sys.exit(f"Refusing to {action} {image}: it is a simulator test image ({reason}). "
                         "Simulator images trust a throwaway signing key and must never reach a board. "
                         "Rebuild without SEDS_FIRMWARE_SIM_TEST (e.g. ./build.py build --release) and use that image.")


def launchcore_source_dir(buildir: Path) -> Path:
        configured = _cache_value(buildir / "CMakeCache.txt", "FETCHCONTENT_SOURCE_DIR_SEDSLAUNCHCORE")
        if not configured:
                configured = _cache_value(buildir / "CMakeCache.txt", "SEDS_LAUNCHCORE_SOURCE_DIR")
        if configured:
                return Path(configured)
        old = buildir / "_deps" / "sedslaunchcore-src"
        cached = sorted((PROJECT / ".deps").glob("launchcore-*"), key=lambda p: p.stat().st_mtime, reverse=True)
        return old if old.exists() or not cached else cached[0]


def sign_application_image(buildir: Path, options: dict, factory: bool = False) -> bool:
        """Sign the packaged image for the configured bootloader (no-op for nosign);
        with factory=True also rebuild the factory image until it holds the
        signed image (only mkfactory runs again, unless the build relinks)."""
        image = buildir / f"{FIRMWARE_NAME}.launchcore.img"
        try:
                return launchcore_signing.sign_and_package(
                        lambda _kind, message: print(message), signing_plan(options), PROJECT,
                        buildir, launchcore_source_dir(buildir), image,
                        rebuild_factory=(lambda: build(buildir, "factory-image")) if factory else None,
                        factory=buildir / f"{FIRMWARE_NAME}.factory.bin",
                        slot_offset=board_macro_optional("SLOT_A_BASE") - board_macro_optional("INTERNAL_FLASH_BASE"))
        except subprocess.CalledProcessError as error:
                sys.exit(f"Signing {image.name} failed (exit {error.returncode}); the signing tool's message above says why. "
                         "If it was the passphrase: give the team key passphrase at the prompt, with --passphrase-fd/--passphrase-file, or remember "
                         "it with LaunchCore's tools/launchcore_keys.py remember; bench builds can use "
                         "--no-sign (legacy token: nosign).")
        except RuntimeError as error:
                sys.exit(str(error))


def select_artifact(buildir: Path, image: str, options: dict | None = None) -> tuple[Path, str]:
        ota_layout, ota_secondary_size = detect_ota_layout()
        automatic_base = None
        if image == "ota" and ota_layout == "delta":
                previous = buildir / f"{FIRMWARE_NAME}.launchcore.img"
                if previous.exists():
                        automatic_base = buildir / f".{FIRMWARE_NAME}.ota-base.launchcore.img"
                        shutil.copy2(previous, automatic_base)
        target = {
                "factory": "factory-image",
                "bootloader": f"{FIRMWARE_NAME}Bootloader",
                "firmware": FIRMWARE_NAME,
                "ota": FIRMWARE_NAME,
        }[image]
        build(buildir, target)
        if image != "bootloader":
                # The factory image embeds the packaged application: it is
                # rebuilt from the signed image.
                sign_application_image(buildir, options or {}, factory=image == "factory")
        if image == "factory":
                path, address = buildir / f"{FIRMWARE_NAME}.factory.bin", FC_ADDR
        elif image in ("firmware", "ota"):
                path, address = buildir / f"{FIRMWARE_NAME}.launchcore.img", APP_ADDR
        else:
                path = objcopy(buildir, f"{FIRMWARE_NAME}Bootloader.elf")
                address = FC_ADDR
        if not path.exists():
                sys.exit(f"Expected {image} artifact at {path}")
        if not is_sim_test_dir(buildir):
                # Before the OTA package is made from it: a delta .seds no
                # longer carries the marker in plain bytes.
                refuse_sim_test_image(path, buildir, f"package the {image} image")
        if image == "ota":
                ota_path = buildir / f"{FIRMWARE_NAME}.seds"
                if automatic_base is not None:
                        launchcore_source = launchcore_source_dir(buildir)
                        delta_tool = launchcore_source / "tools" / "mkdelta.py"
                        erase_size = board_macro_optional("FLASH_ERASE_SIZE")
                        slot_size = board_macro_optional("SLOT_A_SIZE")
                        if delta_tool.exists() and erase_size and slot_size:
                                delta = subprocess.run([
                                        sys.executable, str(delta_tool),
                                        "--base", str(automatic_base), "--target", str(path),
                                        "--output", str(ota_path), "--erase-size", hex(erase_size),
                                        "--slot-size", hex(slot_size),
                                        "--delta-slot-size", hex(ota_secondary_size),
                                ], capture_output=True, text=True)
                                automatic_base.unlink(missing_ok=True)
                                if delta.returncode == 0:
                                        print("Built reversible-delta OTA from the BSP delta layout.")
                                        return ota_path, ""
                if automatic_base is not None:
                        automatic_base.unlink(missing_ok=True)
                shutil.copy2(path, ota_path)
                path = ota_path
                route = {"ab": "A/B slot", "staging": "single-slot staging",
                         "recovery": "bootloader recovery", "delta": "bootloader recovery"}[ota_layout]
                print(f"Built full-image OTA for {route}; not a live delta upload.")
                if ota_layout in ("delta", "recovery"):
                        print("FC requires a wired factory flash for this fallback: ./build.py release flash-st")
        print(f"Built {image} image: {path} (flash address {address})")
        return path, address


def run_dfu(cmd: list[str]):
        proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                bufsize=0,
        )
        output_chunks = []
        line_chunks = []
        deferred_status = ""
        assert proc.stdout is not None
        stream = io.TextIOWrapper(
                proc.stdout, encoding="utf-8", errors="replace", newline=""
        )
        while text := stream.read(1):
                output_chunks.append(text)
                line_chunks.append(text)
                if text in ("\r", "\n"):
                        line = "".join(line_chunks)
                        line_chunks.clear()
                        if "dfu-util: Error during download get_status" in line:
                                deferred_status += line
                        else:
                                print(line, end="", flush=True)
        if line_chunks:
                line = "".join(line_chunks)
                if "dfu-util: Error during download get_status" in line:
                        deferred_status += line
                else:
                        print(line, end="", flush=True)
        returncode = proc.wait()
        output = "".join(output_chunks)
        reset_disconnect = (
                returncode == 74
                and "File downloaded successfully" in output
                and "Submitting leave request" in output
                and "Error during download get_status" in output
        )
        if reset_disconnect:
                return
        if deferred_status:
                print(deferred_status, end="", flush=True)
        if returncode != 0:
                sys.exit(f"Command failed (exit {returncode}): dfu-util")


sys.path.insert(0, str(Path(__file__).resolve().parent))
import seds_stlink  # noqa: E402  (seds_stlink.py: which ST-Link to flash with)

# STM32 device ID of this board's MCU (the flash refuses any other target).
EXPECTED_DEVICE_ID = 0x478


def _choose_stlink(writes, options: dict):
        """The ST-Link serial to flash with when several are attached: this
        board's MCU, then this repository's firmware, else ask (seds_stlink)."""
        image, at = writes[0]
        try:
                return seds_stlink.choose(seds_stlink.find_cli(), EXPECTED_DEVICE_ID, Path(image),
                                          int(str(at).split(":")[0], 0), explicit=options.get("stlink-serial"),
                                          say=lambda kind, message: print(message))
        except seds_stlink.StlinkError as e:
                sys.exit(str(e))


def verify_stm32_target(exe: str, connect: str) -> None:
    """Refuse a CubeProgrammer write when the connected MCU family is wrong."""
    probe = subprocess.run([exe, "-c", *connect.split()], capture_output=True,
                           text=True, timeout=30)
    output = re.sub(r"\x1b\[[0-9;]*m", "", probe.stdout + probe.stderr)
    found = re.search(r"Device ID\s*:\s*(0x[0-9a-fA-F]+)", output)
    if probe.returncode or found is None or int(found.group(1), 16) != 0x478:  # 0x478 == EXPECTED_DEVICE_ID
        actual = found.group(1) if found else "unidentified"
        raise RuntimeError(f"Refusing flash: expected STM32 device 0x478, got {actual}. Check ST-Link wiring.")


SETTINGS_WIPED = (
        "boot identity (boot generation restarts at 1)",
        "recovery floor (replay cutoff for recovery requests)",
        "commissioning marker, including a PENDING Stop hold",
        "persisted flight state (the FC boots in Startup)",
        "underglow and buzzer settings",
)


def factory_flash_writes(path: Path, address: str, options: dict, workdir: Path) -> list[tuple[Path, str]]:
        """Images to write, in order. A factory flash first writes erased (0xFF)
        blocks over both LaunchCore metadata pages, so the factory image's
        sequence-1 record cannot lose to an older record left in metadata1
        (DAQ, 2026-11-30), and over the persistent store (it lies past the
        factory image, so a reflash never touched it) unless keep-settings is
        given. Programmers erase every page they write. An application-only
        flash erases neither: the bootloader adopts a valid new image as a
        pending trial."""
        writes = [(path, address)]
        if options.get("image", "factory") != "factory":
                return writes
        try:
                layout = launchcore_flash_layout.FlashLayout.from_board(PROJECT)
        except launchcore_flash_layout.LayoutError as error:
                sys.exit(str(error))
        keep = bool(options.get("keep-settings"))
        regions = layout.factory_erase(erase_persist=not keep)
        blocks = []
        for region in regions:
                block = workdir / f"factory-erase-{region.base:08x}.bin"
                block.write_bytes(b"\xff" * region.size)
                blocks.append((block, hex(region.base)))
                print(f"Factory flash erases {region.describe()}.")
        if keep:
                print(f"Persistent settings at {hex(layout.persist_base)} kept (--keep-settings).")
        else:
                print(f"The persistent store at {hex(layout.persist_base)} ({layout.persist_size} bytes) is wiped:")
                for item in SETTINGS_WIPED:
                        print(f"  - {item}")
                print("Pass --keep-settings (legacy token: keep-settings) to keep them.")
        return [*blocks, *writes]


def factory_erase_pages(options: dict) -> list[str]:
        """STM32_Programmer_CLI -e arguments for a factory flash (on top of the
        erased blocks, so the result never depends on how 0xFF data is written)."""
        if options.get("image", "factory") != "factory":
                return []
        layout = launchcore_flash_layout.FlashLayout.from_board(PROJECT)
        return launchcore_flash_layout.stm32prog_erase_args(
                layout.factory_erase(erase_persist=not options.get("keep-settings")))


def flash(path: Path, address: str, options: dict, workdir: Path | None = None):
        if not address:
                sys.exit("Delta OTA files cannot be flashed directly. Upload the .seds through GroundStation, or build a factory image for wired flashing.")
        if not path.exists():
                sys.exit(f"Expected BIN at {path}")
        refuse_sim_test_image(path, workdir or path.parent, "flash")
        writes = factory_flash_writes(path, address, options, workdir or path.parent)

        if options["flash-dfu"]:
                require_tool("dfu-util")
                for index, (image, at) in enumerate(writes):
                        last = index == len(writes) - 1
                        dfuse_address = at if ":" in at or not last else f"{at}:leave"
                        run_dfu([ "dfu-util", "-a", "0", "-s", dfuse_address, "-D", str(image)])
        elif options["flash-st"]:
                stm32prog = shutil.which(STM32_PROG_CLI) or seds_stlink.find_cli() or require_tool(STM32_PROG_CLI)
                serial = _choose_stlink(writes, options)
                sn = [f"sn={serial}"] if serial else []
                verify_stm32_target(stm32prog, " ".join(["port=SWD", *sn, "mode=UR", "reset=HWrst"]))
                cmd = [ stm32prog, "-c", "port=SWD", *sn, "mode=UR", "reset=HWrst"]
                cmd += factory_erase_pages(options)
                for image, at in writes:
                        cmd += ["-w", str(image), at]
                run(cmd + ["-v", "-rst"])
        elif options["flash-stlink"]:
                stflash = require_tool("st-flash")
                serial = _choose_stlink(writes, options)
                sn = ["--serial", serial] if serial else []
                for index, (image, at) in enumerate(writes):
                        last = index == len(writes) - 1
                        run(_st_flash_freq([stflash, *sn, *(["--reset"] if last else []), "write", str(image), at]))


def gdb_st_session(path: Path):
        try:
                subprocess.Popen(["st-util"],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        start_new_session=True
                )
        except Exception as e:
                sys.exit(f"St-util failed: {e}")
        
        timeout = time.time() + 5.0

        while time.time() < timeout:
                try:
                        sock = socket.create_connection(
                                (DEBUG_HOST, DEBUG_PORT),
                                timeout=0.5
                        )
                        sock.close()
                        break
                except Exception:
                        time.sleep(0.1)
        else:
                sys.exit("STLink connection failed")

        print("You can now attach gdb and/or end debugging session")
        # For example:
        # gdb build/Debug/FlightComputer26.bin
        # (gdb) target extended-remote 127.0.0.1:4242
        # killall st-util


def clean(path: Path):
        try:
                removed, reclaimed = clean_generated(BUILDDIR, path)
        except ValueError as error:
                sys.exit(str(error))
        for target in removed:
                print(f"Cleaned build artifacts: {target}")
        if not removed:
                print("Already clean")
        print(f"Reclaimed approximately {format_reclaimed(reclaimed)} ({reclaimed:,} allocated file bytes)")


def asmgen(buildir: Path):
        path = buildir / f"{FIRMWARE_NAME}.asm"

        elf_path = buildir / ELF

        if not elf_path.exists():
                sys.exit(f"Expected ELF at {elf_path}")

        # Deduce assembly from ELF
        proc = run([
                "arm-none-eabi-objdump",
                "-d",
                "-S",
                str(elf_path)],
                pipeline=True
        )

        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
                f.write(proc.stdout)

        print(f"Written assembly code to {path}")


class _TestUI:
        def say(self, level: str, message: str) -> None:
                print(f"[{level}] {message}")


def run_gtests() -> None:
        source = PROJECT / "tests" / "gtest"
        cmake = shutil.which("cmake")
        if cmake is None:
                raise RuntimeError(
                        "CMake is required for GoogleTest but was not found on PATH."
                )
        build_dir = BUILDDIR / "host-gtests"
        generator = "Ninja" if shutil.which("ninja") else "Unix Makefiles"
        subprocess.run([
                cmake, "-S", str(source), "-B", str(build_dir), "-G", generator,
        ], cwd=PROJECT, check=True)
        subprocess.run([
                cmake, "--build", str(build_dir), "--parallel",
        ], cwd=PROJECT, check=True)
        subprocess.run([
                "ctest", "--test-dir", str(build_dir), "--output-on-failure",
                "--no-tests=error",
        ], cwd=PROJECT, check=True)


def print_test_summary(results: list[tuple[str, str]]) -> None:
        width = max([len("Test stage"), *(len(name) for name, _ in results)])
        print("\nFirmware test summary")
        print(f"{'Test stage':<{width}}  Result")
        print(f"{'-' * width}  ------")
        for name, result in results:
                print(f"{name:<{width}}  {result}")
        passed = sum(result == "PASS" for _, result in results)
        if passed == len(results):
                print(f"[OK] All {passed} test stages passed.")
        else:
                print(f"[ERR] {passed}/{len(results)} completed test stages passed.")


def test_failure_help(stage: str) -> str:
        if stage == "Docker readiness":
                return "Start Docker Desktop/the Docker daemon and verify 'docker info' works."
        if stage == "GoogleTest unit tests":
                return (
                        "Install CMake and a C++17 compiler. GoogleTest is found locally "
                        "or fetched automatically."
                )
        if stage == "Python unit tests":
                return "Read the first assertion above and run the named unittest directly."
        if "build" in stage.lower():
                return (
                        "Confirm the ARM GNU toolchain, CMake, Ninja, Rust, and Cargo "
                        "are on PATH; clear only the selected build cache if it is stale."
                )
        if stage == "Long-duration memory profile":
                return (
                        "Inspect the probe table for pool loss, low-water, allocation "
                        "failures, or stack errors."
                )
        if stage == "Disconnected CAN survival":
                return (
                        "Inspect CAN TX-failure and stack probes. The board must remain alive "
                        "when no peer acknowledges its transmissions."
                )
        if stage == "Network discovery and time sync":
                return (
                        "Check the FDCAN link and require both discovery_seen and "
                        "timesync_valid to raise network_ready."
                )
        return (
                "Review the simulator matrix for the failed row, especially memory probes, "
                "peripheral configuration, and boot/OTA artifacts."
        )


def run_test_stage(results: list[tuple[str, str]], stage: str, action) -> None:
        try:
                action()
        except Exception as exc:
                results.append((stage, "FAIL"))
                print_test_summary(results)
                detail = str(exc).strip() or type(exc).__name__
                raise RuntimeError(
                        f"{stage} failed.\n\nPossible solutions:\n"
                        f"- {test_failure_help(stage)}\n\nDetails: {detail}"
                ) from None
        results.append((stage, "PASS"))


def parse_test_options(argv: list[str]) -> tuple[bool, bool, bool]:
        all_tests = "--all" in argv or "--full" in argv
        release = "--release" in argv
        ultra_soak = "--ultra-soak" in argv
        known = {"--all", "--full", "--release", "--ultra-soak"}
        unknown = [arg for arg in argv if arg not in known]
        if unknown:
                sys.exit(f"Unrecognized test option: {unknown[0]}")
        if ultra_soak and not all_tests:
                sys.exit("--ultra-soak requires --all (or --full).")
        return all_tests, release, ultra_soak


def run_tests(argv: list[str], *, build_args: argparse.Namespace | None = None) -> None:
        all_tests, release, ultra_soak = parse_test_options(argv)
        results: list[tuple[str, str]] = []
        def prepare_sdk():
                import runpy
                runpy.run_path(str(PROJECT / "tests/native_sdk.py"))["prepare_native_sdk"](PROJECT)
        run_test_stage(results, "Host SDK native prerequisite", prepare_sdk)
        run_test_stage(results, "Python unit tests", lambda: subprocess.run([
                sys.executable, "-m", "unittest", "discover", "-s", "tests",
                "-p", "test_*.py",
        ], cwd=PROJECT, check=True))
        run_test_stage(results, "GoogleTest unit tests", run_gtests)
        if not all_tests:
                print_test_summary(results)
                return
        # Qualification needs observability probes that are intentionally
        # excluded from production/flash builds.
        os.environ["SEDS_FIRMWARE_SIM_TEST"] = "1"
        from sim.run_full import (
                require_docker,
                run_full_simulation,
                run_memory_profile,
                run_network_simulation,
                run_unacknowledged_can_simulation,
        )
        run_test_stage(results, "Docker readiness", require_docker)
        preset = "Release" if release else "Debug"
        # Simulator images get their own folder (build/<subdir>-SimTest), so
        # build/Release and build/Debug never hold a simulator image that a
        # later wired flash could pick up.
        build_subdir = (build_args.build_subdir or preset) if build_args else preset
        if not build_subdir.endswith(SIM_TEST_SUFFIX):
                build_subdir += SIM_TEST_SUFFIX
        buildir = BUILDDIR / build_subdir
        script = Path(__file__).resolve()
        def build_test_image(image: str) -> None:
                if build_args is None:
                        subprocess.run([sys.executable, str(script), "build", f"--{preset.lower()}",
                                        "--image", image, "--build-subdir", build_subdir], check=True)
                else:
                        # Use the same options as a normal modern build. Do not
                        # silently replace the selected allocator/store with the
                        # defaults of a fresh legacy child invocation.
                        _, options = cli_build_options(build_args)
                        configure(buildir, preset, options)
                        select_artifact(buildir, image, options)
        run_test_stage(
                results, "Factory firmware build",
                lambda: build_test_image("factory"),
        )
        run_test_stage(
                results, "OTA package build",
                lambda: build_test_image("ota"),
        )
        run_test_stage(
                results, "Firmware simulation",
                lambda: run_full_simulation(
                        _TestUI(), PROJECT, "stm32h5",
                        build_subdir
                ),
        )
        run_test_stage(
                results, "Allocator stress and memory probes",
                lambda: run_memory_profile(
                        _TestUI(), PROJECT, "stm32h5", build_subdir
                ),
        )
        run_test_stage(
                results, "Disconnected CAN survival",
                lambda: run_unacknowledged_can_simulation(
                        _TestUI(), PROJECT, "stm32h5", build_subdir
                ),
        )
        run_test_stage(
                results, "Network discovery and time sync",
                lambda: run_network_simulation(
                        _TestUI(), PROJECT, "stm32h5", build_subdir
                ),
        )
        if ultra_soak:
                run_test_stage(
                        results, "10-minute network fault/rejoin soak",
                        lambda: run_network_simulation(
                                _TestUI(), PROJECT, "stm32h5", build_subdir,
                                ultra_soak=True,
                        ),
                )
        print_test_summary(results)


FLAG_HELP = {
    "fullcmd": ("full-cmd", "Disable legacy one-byte command compatibility."),
    "notelemetry": ("no-telemetry", "Disable telemetry and dependent GPS/SD features."),
    "nogps": ("no-gps", "Disable the external GPS device."),
    "nosd": ("no-sd", "Disable on-board SD logging."),
    "nousb": ("no-usb", "Disable USB enumeration."),
    "asm": ("asm", "Generate application assembly after the build."),
    "bench": ("bench", "Enable project benchmarks."),
    "userflags": ("user-flags", "Use the project compiler flags in Debug too."),
    "sensortest": ("sensor-test", "Enable synchronous sensor tests; requires no telemetry."),
    "gmath": ("math-debug", "Report math API errors with file and line."),
    "lunatic": ("ignore-states", "Bypass flight-state checks for critical commands (test only)."),
    "simulation": ("simulation", "Use simulation thresholds in user configuration."),
    "manualconfirm": ("manual-confirm", "Require operator confirmation for critical actions."),
    "exspinlock": ("export-spinlock", "Use the experimental library spinlock instead of a mutex."),
    "alloctest": ("alloc-test", "Enable allocation diagnostics."),
    "fakestation": ("fake-station", "Enable the simulated GroundStation task."),
    "zstddecode": ("zstd-decode", "Decode zstd SEDSnet payloads and advertise it (FC_ZSTD_DECODE; needs ~31 KB of SEDSnet heap, which the H523 FC does not have)."),
    "groundtest": ("ground-test", "Integrated ground test image: the SD-card CSV replay and the thrust source after Launch, the real pyro outputs firing at the deployment events, with the network SD read service (also lists /IGT). Never for flight."),
    "groundthrust": ("ground-test-thrust", "Alias of --ground-test (the one ground-test image has the CSV replay and the thrust source)."),
    "stlink": ("stlink", "Open the ST-Link debugger after a Debug build."),
    "configure": ("configure-only", "Configure CMake and exit without building."),
}

def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Build, test and flash FlightComputer firmware. Legacy preset/token commands remain supported.")
    def globals_for(p, nested=False):
        default = argparse.SUPPRESS if nested else None
        p.add_argument("--toolchain", default=default, help="CMake toolchain file (default: cmake/gcc-arm-none-eabi.cmake).")
        p.add_argument("--generator", default=argparse.SUPPRESS if nested else "Ninja", help="CMake generator (default: Ninja).")
        p.add_argument("--build-subdir", default=default, help="Folder under build/ (default: Debug or Release).")
        p.add_argument("--trace", action="store_true", default=argparse.SUPPRESS if nested else False, help="Show Python tracebacks on failures.")
    globals_for(parser)
    commands = parser.add_subparsers(dest="cmd", required=True)
    for command, description in (("build","Configure and build firmware."),("flash","Build and flash firmware."),("test","Run unit and optional integration tests."),("clean","Remove build/ and CRC32 artifacts; report reclaimed space.")):
        p = commands.add_parser(command, help=description, description=description)
        globals_for(p, True)
        mode = p.add_mutually_exclusive_group()
        mode.add_argument("--release", action="store_true", help="Build with Release size optimization.")
        mode.add_argument("--debug", action="store_true", help="Debug build (default).")
        p.add_argument("--allocator", choices=("threadx","tlsf"), default="tlsf", help="SEDSnet heap allocator; ThreadX continues scheduling (default: tlsf).")
        p.add_argument("--packet-store", choices=("heap","compact"), default="compact", help="Compact packet arena (default); uses main unless --sedsnet-ref is explicit.")
        p.add_argument("--sedsnet-ref", choices=("main","dev"), help="Fetch current branch commit, with an on-disk offline fallback.")
        p.add_argument("--sedsnet-offline", action="store_true", help="Use a compatible on-disk SEDSnet without fetching.")
        watchdog = p.add_mutually_exclusive_group()
        watchdog.add_argument("--watchdog", dest="watchdog", action="store_true", default=True, help="Enable the task-progress hardware watchdog (default).")
        watchdog.add_argument("--no-watchdog", dest="watchdog", action="store_false", help="Disable the hardware watchdog for diagnostics.")
        p.add_argument("--image", choices=("factory","firmware","bootloader","ota"), default="factory", help="Build artifact (default: matching bootloader and application factory image).")
        p.add_argument("--ota", action="store_true", help="Shortcut for --image ota; use the previous build as baseline.")
        launchcore_signing.add_arguments(p)
        for key,(flag,help_text) in FLAG_HELP.items():
            aliases = ["--"+flag]
            if flag != key: aliases.append("--"+key)
            p.add_argument(*aliases, dest=key, action="store_true", help=help_text)
        if command == "flash":
            p.add_argument("--keep-settings", action="store_true", help="Keep the persistent store on a factory flash (default: erase it).")
            p.add_argument("--method", choices=("stm32prog-cli","dfu","st-flash"), default="stm32prog-cli", help="Programmer (default: STM32CubeProgrammer over SWD).")
            p.add_argument("--stlink-serial", default=None, metavar="SN", help="ST-Link serial to flash with when several are attached (default: this board's MCU, then its running firmware, else ask; env SEDS_STLINK_SERIAL).")
        if command == "test":
            p.add_argument("--all", "--full", dest="all_tests", action="store_true", help="Also run library, simulator and linked-firmware tests (simulator images build in build/<subdir>-SimTest).")
            p.add_argument("--ultra-soak", action="store_true", help="Run the extended soak; requires --all.")
    return parser

def cli_build_options(args):
    options = {key: False for key in ALL_OPTIONS}
    for key in FLAG_HELP: options[key] = getattr(args,key,False)
    options["allocator-tlsf"] = args.allocator == "tlsf"
    options["packet-store-compact"] = args.packet_store == "compact"
    options["sedsnet-ref"] = args.sedsnet_ref or "main"
    options["sedsnet-offline"] = getattr(args, "sedsnet_offline", False)
    options["no-watchdog"] = not args.watchdog
    options["watchdog"] = args.watchdog
    options["image"] = "ota" if args.ota else args.image
    options["toolchain"] = args.toolchain
    options["generator"] = args.generator
    options["keep-settings"] = getattr(args, "keep_settings", False)
    options["stlink-serial"] = getattr(args, "stlink_serial", None)
    options["signing-args"] = args
    options["nosign"] = bool(getattr(args, "no_sign", False))
    if args.cmd == "flash":
        key = {"stm32prog-cli":"flash-st","dfu":"flash-dfu","st-flash":"flash-stlink"}[args.method]
        options[key] = True
    return "Release" if args.release else "Debug", options


def main() -> None:
    os.chdir(PROJECT)
    argv = sys.argv[1:]
    modern = bool(argv and (argv[0] in ("build","flash","test","clean") or argv[0].startswith("-")))
    if modern:
        args = make_parser().parse_args(argv)
        if args.cmd == "test":
            tests = (["--release"] if args.release else []) + (["--all"] if args.all_tests else []) + (["--ultra-soak"] if args.ultra_soak else [])
            run_tests(tests, build_args=args)
            return
        preset, options = cli_build_options(args)
        buildir = BUILDDIR / (args.build_subdir or preset)
        if args.cmd == "clean":
            clean(buildir if args.build_subdir or args.release or args.debug else BUILDDIR)
            return
    else:
        preset, options = parse(argv)
        buildir = BUILDDIR / preset
    if options["clean"]:
        clean(buildir)
        return
    if os.environ.get("SEDS_FIRMWARE_SIM_TEST") == "1":
        if options["flash-dfu"] or options["flash-st"] or options["flash-stlink"]:
            sys.exit("Refusing to flash with SEDS_FIRMWARE_SIM_TEST=1: simulator images trust a throwaway "
                     "signing key and must never reach a board. Unset it and rebuild.")
        if not is_sim_test_dir(buildir):
            sys.exit(f"SEDS_FIRMWARE_SIM_TEST=1 builds go only into a build/*{SIM_TEST_SUFFIX} folder "
                     f"(e.g. --build-subdir {preset}{SIM_TEST_SUFFIX}), never {buildir}. "
                     "Unset SEDS_FIRMWARE_SIM_TEST for a flight or bench build.")
    configure(buildir, preset, options)
    if options["configure"]: return
    executable, address = select_artifact(buildir, options["image"], options)
    if options["asm"] and options["image"] != "bootloader": asmgen(buildir)
    if options["flash-dfu"] or options["flash-st"] or options["flash-stlink"]:
        flash(executable, address, options, buildir)
    elif preset != "Release" and options["stlink"]:
        gdb_st_session(executable)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as exc:
        if "--trace" in sys.argv:
            raise
        print(str(exc), file=sys.stderr)
        raise SystemExit(1)
