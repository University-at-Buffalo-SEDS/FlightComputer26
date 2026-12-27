"""Simulator test images (SEDS_FIRMWARE_SIM_TEST=ON, throwaway signing key)
must never reach hardware: they are built only into build/*-SimTest folders,
and every flash and package path refuses them."""

import contextlib
import io
import os
import re
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import build

ROOT = Path(build.__file__).resolve().parent
FLASH_OPTIONS = {"flash-dfu": False, "flash-st": False, "flash-stlink": True, "keep-settings": True}


class SimImageMarkerTests(unittest.TestCase):
    def test_marker_is_linked_into_simulator_builds_only(self):
        marker = (ROOT / "Core/Src/sim_image_marker.c").read_text(encoding="utf-8")
        self.assertIn('"' + build.SIM_TEST_IMAGE_MARKER.decode("ascii") + '"', marker)
        self.assertIn("#ifndef SEDS_FIRMWARE_SIM_TEST", marker)
        for cmake in ("CMakeLists.txt", "cmake/launchcore_stm32.cmake"):
            text = (ROOT / cmake).read_text(encoding="utf-8")
            with self.subTest(cmake):
                # Added only inside an if(SEDS_FIRMWARE_SIM_TEST) block, and
                # kept through LTO/--gc-sections by an explicit link root.
                blocks = [block for block in re.findall(r"if\(SEDS_FIRMWARE_SIM_TEST\)(.*?)endif\(\)", text, re.S)
                          if "sim_image_marker.c" in block]
                self.assertEqual(len(blocks), 1, cmake)
                self.assertIn("--undefined=seds_sim_test_image_marker", blocks[0])
                code = [line for line in text.splitlines() if not line.lstrip().startswith("#")]
                self.assertEqual(sum("sim_image_marker.c" in line for line in code), 1)


class SimImageRefusalTests(unittest.TestCase):
    def _image(self, directory: Path, data: bytes, name="FlightComputer26.factory.bin") -> Path:
        image = directory / name
        image.write_bytes(data)
        return image

    def test_flash_refuses_an_image_carrying_the_sim_marker(self):
        # A copied .bin has no CMake cache beside it: the marker alone catches it.
        with tempfile.TemporaryDirectory() as directory:
            image = self._image(Path(directory), b"\xff" * 64 + build.SIM_TEST_IMAGE_MARKER + b"\0" * 8)
            with mock.patch.object(build, "run") as ran, \
                    mock.patch.object(build, "require_tool", return_value="st-flash"), \
                    self.assertRaises(SystemExit) as refused:
                build.flash(image, build.FC_ADDR, dict(FLASH_OPTIONS), Path(directory))
            ran.assert_not_called()
            self.assertIn("simulator test image", str(refused.exception))

    def test_flash_refuses_a_build_configured_for_the_simulator(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "CMakeCache.txt").write_text("SEDS_FIRMWARE_SIM_TEST:BOOL=ON\n")
            image = self._image(folder, b"plain flight bytes")
            with mock.patch.object(build, "run") as ran, \
                    mock.patch.object(build, "require_tool", return_value="st-flash"), \
                    self.assertRaises(SystemExit) as refused:
                build.flash(image, build.FC_ADDR, dict(FLASH_OPTIONS), folder)
            ran.assert_not_called()
            self.assertIn("SEDS_FIRMWARE_SIM_TEST", str(refused.exception))

    def test_flash_accepts_a_flight_image(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "CMakeCache.txt").write_text("SEDS_FIRMWARE_SIM_TEST:BOOL=OFF\n")
            image = self._image(folder, b"plain flight bytes")
            with mock.patch.object(build, "run") as ran, \
                    mock.patch.object(build, "require_tool", return_value="st-flash"), \
                    mock.patch.object(build, "_choose_stlink", return_value=None), \
                    contextlib.redirect_stdout(io.StringIO()):
                build.flash(image, build.FC_ADDR, dict(FLASH_OPTIONS), folder)
            self.assertTrue(ran.called)

    def _select(self, folder: Path, image: str, data: bytes):
        def fake_build(selected_dir, _target):
            (selected_dir / "FlightComputer26.launchcore.img").write_bytes(data)
            (selected_dir / "FlightComputer26.factory.bin").write_bytes(data)
        with mock.patch.object(build, "build", side_effect=fake_build), \
                mock.patch.object(build, "detect_ota_layout", return_value=("recovery", 0)), \
                mock.patch.object(build, "sign_application_image", return_value=False), \
                contextlib.redirect_stdout(io.StringIO()):
            return build.select_artifact(folder, image)

    def test_packaging_refuses_a_sim_image_outside_a_sim_test_folder(self):
        for image in ("factory", "firmware", "ota"):
            with self.subTest(image), tempfile.TemporaryDirectory() as directory:
                folder = Path(directory) / "Release"
                folder.mkdir()
                with self.assertRaises(SystemExit) as refused:
                    self._select(folder, image, b"app" + build.SIM_TEST_IMAGE_MARKER)
                self.assertIn("simulator test image", str(refused.exception))
                self.assertFalse((folder / "FlightComputer26.seds").exists())

    def test_packaging_keeps_sim_images_in_sim_test_folders(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory) / ("Release" + build.SIM_TEST_SUFFIX)
            folder.mkdir()
            artifact, _address = self._select(folder, "ota", b"app" + build.SIM_TEST_IMAGE_MARKER)
            self.assertEqual(artifact, folder / "FlightComputer26.seds")

    def test_sim_build_is_refused_outside_a_sim_test_folder(self):
        with mock.patch.dict(os.environ, {"SEDS_FIRMWARE_SIM_TEST": "1"}), \
                mock.patch.object(sys, "argv", ["build.py", "build", "--release"]), \
                mock.patch.object(build, "configure") as configured, \
                self.assertRaises(SystemExit) as refused:
            build.main()
        configured.assert_not_called()
        self.assertIn(build.SIM_TEST_SUFFIX, str(refused.exception))

    def test_sim_build_is_never_flashed_even_from_a_sim_test_folder(self):
        argv = ["build.py", "flash", "--release", "--build-subdir", "Release" + build.SIM_TEST_SUFFIX]
        with mock.patch.dict(os.environ, {"SEDS_FIRMWARE_SIM_TEST": "1"}), \
                mock.patch.object(sys, "argv", argv), \
                mock.patch.object(build, "configure") as configured, \
                self.assertRaises(SystemExit):
            build.main()
        configured.assert_not_called()


class FullTestLeavesReleaseAloneTests(unittest.TestCase):
    def test_test_all_builds_and_runs_only_sim_test_folders(self):
        from sim import run_full
        with tempfile.TemporaryDirectory() as directory, contextlib.chdir(Path.cwd()):
            root = Path(directory)
            commands = []
            with contextlib.redirect_stdout(io.StringIO()), \
                    mock.patch.object(build, "PROJECT", root), \
                    mock.patch.object(build, "BUILDDIR", root / "build"), \
                    mock.patch.object(sys, "argv", ["build.py", "test", "--all", "--release"]), \
                    mock.patch.dict(os.environ, {}, clear=False), \
                    mock.patch("runpy.run_path", return_value={"prepare_native_sdk": lambda _p: None}), \
                    mock.patch.object(build.subprocess, "run"), \
                    mock.patch.object(build, "run_gtests"), \
                    mock.patch.object(build, "run", side_effect=commands.append), \
                    mock.patch.object(build, "select_artifact") as artifact, \
                    mock.patch.object(run_full, "require_docker", return_value="docker"), \
                    mock.patch.object(run_full, "run_full_simulation") as standalone, \
                    mock.patch.object(run_full, "run_memory_profile") as memory, \
                    mock.patch.object(run_full, "run_unacknowledged_can_simulation") as disconnected, \
                    mock.patch.object(run_full, "run_network_simulation") as network:
                os.environ.pop("SEDS_FIRMWARE_SIM_TEST", None)
                build.main()
            sim_dir = root / "build" / ("Release" + build.SIM_TEST_SUFFIX)
            self.assertEqual(len(commands), 2)
            for command in commands:
                self.assertEqual(command[command.index("-B") + 1], str(sim_dir))
                self.assertIn("-DSEDS_FIRMWARE_SIM_TEST=ON", command)
            self.assertEqual({call.args[0] for call in artifact.call_args_list}, {sim_dir})
            for stage in (standalone, memory, disconnected, network):
                self.assertEqual(stage.call_args.args[3], "Release" + build.SIM_TEST_SUFFIX)
            self.assertFalse((root / "build" / "Release").exists())

    def test_network_bay_builds_this_board_into_its_sim_test_folder(self):
        from sim import run_full
        command = run_full.network_firmware_build_command(ROOT, "FlightComputer26", True,
                                                          build_subdir=run_full.NETWORK_SIM_BUILD_SUBDIR)
        self.assertEqual(run_full.NETWORK_SIM_BUILD_SUBDIR, "Release" + build.SIM_TEST_SUFFIX)
        self.assertEqual(command[command.index("--build-subdir") + 1], run_full.NETWORK_SIM_BUILD_SUBDIR)
        self.assertIn("--release", command)
        layout = run_full.load_layout_for_build(ROOT, run_full.NETWORK_SIM_BUILD_SUBDIR)
        for artifact in layout["artifacts"].values():
            self.assertEqual(Path(artifact).parts[1], run_full.NETWORK_SIM_BUILD_SUBDIR)


if __name__ == "__main__":
    unittest.main()
