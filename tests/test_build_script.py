import contextlib
import io
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import build


class OtaBuildScriptTests(unittest.TestCase):
    def test_no_telemetry_disables_sdk_but_preserves_local_sd_logging(self):
        args = build.make_parser().parse_args(["build", "--release", "--no-telemetry"])
        _, options = build.cli_build_options(args)
        commands = []
        with tempfile.TemporaryDirectory() as directory:
            with mock.patch.object(build, "PROJECT", Path(directory)):
                with mock.patch.object(build, "run", side_effect=commands.append):
                    build.configure(Path(directory) / "build", "Release", options)
        self.assertIn("-DENABLE_TELEMETRY=OFF", commands[0])
        self.assertIn("-DEXTERNAL_GPS=OFF", commands[0])
        self.assertIn("-DONBOARD_SD=ON", commands[0])

    def test_release_builds_disable_debug_usb_by_default(self):
        options = {name: False for name in build.ALL_OPTIONS}
        commands = []
        with tempfile.TemporaryDirectory() as directory:
            with mock.patch.object(build, "PROJECT", Path(directory)):
                with mock.patch.object(build, "run", side_effect=commands.append):
                    build.configure(Path(directory) / "build", "Release", options)
        command = commands[0]
        self.assertIn("-DUSB_ENUM=OFF", command)
        self.assertNotIn("-DUSB_ENUM=ON", command)

    def test_normal_configure_resets_a_cached_sedsnet_offline_flag(self):
        options = {name: False for name in build.ALL_OPTIONS}
        commands = []
        with tempfile.TemporaryDirectory() as directory:
            with mock.patch.object(build, "PROJECT", Path(directory)):
                with mock.patch.object(build, "run", side_effect=commands.append):
                    build.configure(Path(directory) / "build", "Release", options)
                    build.configure(Path(directory) / "build", "Release",
                                    {**options, "sedsnet-offline": True})
        self.assertIn("-DSEDSNET_OFFLINE=OFF", commands[0])
        self.assertIn("-DSEDSNET_OFFLINE=ON", commands[1])

    def test_zstd_decode_is_always_passed_and_off_unless_asked(self):
        commands = []
        with tempfile.TemporaryDirectory() as directory:
            with mock.patch.object(build, "PROJECT", Path(directory)):
                with mock.patch.object(build, "run", side_effect=commands.append):
                    for argv in (["build", "--release", "--zstd-decode"], ["build", "--release"]):
                        _, options = build.cli_build_options(build.make_parser().parse_args(argv))
                        build.configure(Path(directory) / "build", "Release", options)
        self.assertIn("-DFC_ZSTD_DECODE=ON", commands[0])
        self.assertIn("-DFC_ZSTD_DECODE=OFF", commands[1], "a cached ON from the build before is reset")
        self.assertNotIn("-DFC_ZSTD_DECODE=ON", commands[1])

    def test_release_builds_always_enable_size_and_lto_flags(self):
        source = Path(build.__file__).read_text(encoding="utf-8")
        self.assertIn(
            '"-DCUSTOM_FLAGS=ON" if preset == "Release"',
            source,
        )

    def test_clean_command_removes_the_complete_build_tree(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            build_root = root / "build"
            artifact = build_root / "Release" / "FlightComputer26.elf"
            artifact.parent.mkdir(parents=True)
            artifact.write_bytes(b"firmware")
            with mock.patch.object(build, "BUILDDIR", build_root):
                build.clean(build_root)
            self.assertFalse(build_root.exists())

    def test_clean_rejects_paths_outside_build_directory(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            build_root = root / "build"
            outside = root / "outside"
            outside.mkdir()
            with mock.patch.object(build, "BUILDDIR", build_root):
                with self.assertRaisesRegex(SystemExit, "outside"):
                    build.clean(outside)
            self.assertTrue(outside.exists())

    def test_all_tests_preserve_the_selected_build_mode(self):
        self.assertEqual(build.parse_test_options(["--all"]), (True, False, False))
        self.assertEqual(
            build.parse_test_options(["--all", "--release"]), (True, True, False)
        )
        self.assertEqual(build.parse_test_options(["--full"]), (True, False, False))
        self.assertEqual(
            build.parse_test_options(["--all", "--ultra-soak"]),
            (True, False, True),
        )

    def test_simulation_layout_uses_selected_build_directory(self):
        from sim.run_full import load_layout_for_build

        root = Path(build.__file__).resolve().parent
        layout = load_layout_for_build(root, "Selected_Test_Build")
        expected_mcus = {
            "stm32g4": "stm32g491",
            "stm32h5": "stm32h523",
            "stm32u5": "stm32u585",
        }
        self.assertEqual(layout["mcu"], expected_mcus[layout["architecture"]])
        ioc = next(root.glob("*.ioc")).read_text(encoding="utf-8")
        expected_parts = {
            "stm32g491": "Mcu.CPN=STM32G491",
            "stm32h523": "Mcu.CPN=STM32H523",
            "stm32u585": "Mcu.CPN=STM32U585",
        }
        self.assertIn(expected_parts[layout["mcu"]], ioc)
        for artifact in layout["artifacts"].values():
            self.assertEqual(Path(artifact).parts[1], "Selected_Test_Build")

    def test_all_tests_report_an_unavailable_docker_daemon(self):
        from sim import run_full

        probe = mock.Mock(returncode=1, stdout="", stderr="daemon unavailable")
        with mock.patch.object(run_full.shutil, "which", return_value="/usr/bin/docker"):
            with mock.patch.object(run_full.subprocess, "run", return_value=probe):
                with self.assertRaisesRegex(RuntimeError, "daemon is not available"):
                    run_full.require_docker()

    def test_docker_run_prefix_supports_restricted_hosts(self):
        from sim import run_full

        with mock.patch.dict(run_full.os.environ, {}, clear=True):
            self.assertEqual(run_full.docker_run_prefix("/usr/bin/docker"), ["/usr/bin/docker", "run", "--platform", "linux/amd64", "--rm"])
        with mock.patch.dict(run_full.os.environ, {"SEDS_FIRMWARE_SIM_DOCKER_NETWORK": "host"}, clear=True):
            self.assertEqual(run_full.docker_run_prefix("/usr/bin/docker")[-2:], ["--network", "host"])

    def test_missing_registry_image_is_built_from_a_fresh_clone(self):
        from sim import run_full

        missing = mock.Mock(returncode=1, stdout="", stderr="denied")
        success = mock.Mock(returncode=0, stdout="", stderr="")
        ui = mock.Mock()
        with mock.patch.dict(run_full.os.environ, {}, clear=True):
            with mock.patch.object(run_full.shutil, "which", return_value="/usr/bin/git"):
                with mock.patch.object(
                    run_full.subprocess,
                    "run",
                    side_effect=[missing, missing, missing, missing, success, success],
                ) as execute:
                    image = run_full.resolve_simulator_image(
                        ui, "/usr/bin/docker", Path("/board"), "stm32g4"
                    )

        self.assertEqual(image, "seds-firmware-simulator:local-dev-v0.4.19")
        commands = [call.args[0] for call in execute.call_args_list]
        self.assertIn(
            [
                "/usr/bin/docker",
                "pull",
                "--platform",
                "linux/amd64",
                "ghcr.io/university-at-buffalo-seds/firmwaresimulator:dev",
            ],
            commands,
        )
        pull_call = next(
            call for call in execute.call_args_list
            if call.args[0][:2] == ["/usr/bin/docker", "pull"]
        )
        self.assertNotIn("stdout", pull_call.kwargs)
        self.assertNotIn("stderr", pull_call.kwargs)
        clone = next(command for command in commands if "clone" in command)
        self.assertEqual(clone[clone.index("--branch") + 1], "dev")
        self.assertTrue(
            any(
                command[:2] == ["/usr/bin/docker", "build"]
                and "--progress=plain" in command
                for command in commands
            )
        )
        self.assertFalse(
            any("SIM_ARCH" in argument for command in commands for argument in command)
        )
        self.assertTrue(any("--platform" in command for command in commands))

    def test_generated_layout_is_readable_by_the_container_user(self):
        from sim.run_full import write_container_layout

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            layout = write_container_layout(root, {"name": "test"})
            self.assertEqual(root.stat().st_mode & 0o777, 0o755)
            self.assertEqual(layout.stat().st_mode & 0o777, 0o644)

    def test_disconnected_can_requires_progress_without_fatal_queue_errors(self):
        from sim.run_full import configure_unacknowledged_can_layout

        layout = {
            "execution": {
                "memory_probes": [
                    {"name": "network_ready", "symbol": "network"},
                    {"name": "fdcan_tx_fail", "symbol": "tx_fail", "maximum": 0},
                    {"name": "fdcan_tx_ok", "symbol": "tx_ok"},
                    {"name": "telemetry_loop_completions", "symbol": "loops", "minimum": 1},
                    {"name": "telemetry_link_backpressure", "symbol": "pressure"},
                    {"name": "queue_errors", "symbol": "errors"},
                ]
            }
        }
        configure_unacknowledged_can_layout(layout)
        probes = {
            probe["name"]: probe for probe in layout["execution"]["memory_probes"]
        }

        self.assertNotIn("network_ready", probes)
        self.assertNotIn("maximum", probes["fdcan_tx_fail"])
        self.assertEqual(probes["fdcan_tx_fail"]["minimum"], 1)
        self.assertNotIn("minimum", probes["fdcan_tx_ok"])
        self.assertEqual(probes["telemetry_loop_completions"]["minimum"], 1)
        self.assertEqual(probes["telemetry_link_backpressure"]["minimum"], 1)
        self.assertEqual(probes["queue_errors"]["maximum"], 0)

    def test_dfu_flash_defaults_to_combined_factory_image(self):
        _preset, options = build.parse(["release", "flash-dfu"])
        self.assertEqual(options["image"], "factory")

    def test_dfu_flash_leaves_rom_bootloader_after_download(self):
        image = Path("FlightComputer26.factory.bin")
        # The metadata (and store) erase blocks are separate downloads first
        # (test_factory_flash_settings); only the last one leaves DFU.
        options = {"flash-dfu": True, "flash-st": False, "flash-stlink": False, "keep-settings": True}
        dfu_output = ("Download [=========================] 100%\r"
                      "File downloaded successfully\nSubmitting leave request...\n"
                      "dfu-util: Error during download get_status\n")

        def process(*_args, **_kwargs):
            started = mock.Mock(stdout=io.BytesIO(dfu_output.encode("utf-8")))
            started.wait.return_value = 74
            return started

        visible_output = io.StringIO()
        with tempfile.TemporaryDirectory() as directory, \
                mock.patch.object(Path, "exists", return_value=True), \
                mock.patch.object(build, "require_tool", return_value="dfu-util"), \
                mock.patch.object(build.subprocess, "Popen", side_effect=process) as popen, \
                contextlib.redirect_stdout(visible_output):
            build.flash(image, "0x08000000", options, Path(directory))
        commands = [call.args[0] for call in popen.call_args_list]
        self.assertEqual([command[4] for command in commands], ["0x8078000", "0x08000000:leave"])
        self.assertTrue(commands[0][6].endswith("factory-erase-08078000.bin"))
        self.assertTrue(visible_output.getvalue().endswith(
            dfu_output.replace("dfu-util: Error during download get_status\n", "")))

    def test_ota_option_is_available(self):
        _preset, options = build.parse(["release", "ota"])
        self.assertEqual(options["image"], "ota")

    def test_bsp_ota_layout_detection(self):
        cases = {
            "delta-macro": ("delta", "#define BOARD_DELTA_SIZE 0x6000u\n", "", 0x6000),
            "ab": ("ab", "#define BOARD_SLOT_B_SIZE 0x40000u\n", "", 0x40000),
            "delta-slot-b": (
                "delta",
                "#define BOARD_SLOT_B_SIZE 0x8000u\n",
                "static const int layout = {.slot_b_is_delta = true};\n",
                0x8000,
            ),
            "staging": ("staging", "#define BOARD_APP_STAGING_SIZE 0x50000u\n", "", 0x50000),
            "recovery": ("recovery", "#define BOARD_SLOT_A_SIZE 0x70000u\n", "", 0),
        }
        for label, (expected, config, storage, expected_size) in cases.items():
            with self.subTest(label), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                (root / "Bootloader").mkdir()
                (root / "Bootloader" / "board_config.h").write_text(
                    config, encoding="utf-8"
                )
                (root / "Bootloader" / "storage_internal_flash.c").write_text(
                    storage, encoding="utf-8"
                )
                with mock.patch.object(build, "PROJECT", root):
                    mode, size = build.detect_ota_layout()
                self.assertEqual(mode, expected)
                self.assertEqual(size, expected_size)

    def test_ota_is_a_full_recovery_seds_image(self):
        with tempfile.TemporaryDirectory() as directory:
            build_dir = Path(directory)

            def fake_build(selected_dir, _target):
                (selected_dir / "FlightComputer26.launchcore.img").write_bytes(
                    b"packaged-launchcore-image"
                )

            with mock.patch.object(build, "build", side_effect=fake_build), \
                 mock.patch.object(build, "sign_application_image", return_value=False):
                artifact, address = build.select_artifact(build_dir, "ota")

            self.assertEqual(artifact.suffix, ".seds")
            self.assertEqual(artifact.read_bytes(), b"packaged-launchcore-image")
            self.assertEqual(address, build.APP_ADDR)


    def test_delta_uses_the_configured_launchcore_source(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            build_dir = root / "build"
            build_dir.mkdir()
            launchcore = root / "configured dependency with spaces"
            tool = launchcore / "tools/mkdelta.py"
            tool.parent.mkdir(parents=True)
            tool.write_text("# selected tool fixture\n")
            (build_dir / "CMakeCache.txt").write_text(
                f"FETCHCONTENT_SOURCE_DIR_SEDSLAUNCHCORE:PATH={launchcore}\n")
            (build_dir / "FlightComputer26.launchcore.img").write_bytes(b"old application")
            def configured_build(selected_dir, _target):
                (selected_dir / "FlightComputer26.launchcore.img").write_bytes(b"new application")
            def delta(command, **kwargs):
                self.assertEqual(command[1], str(tool))
                self.assertEqual(Path(command[command.index("--base") + 1]).read_bytes(), b"old application")
                self.assertEqual(Path(command[command.index("--target") + 1]).read_bytes(), b"new application")
                Path(command[command.index("--output") + 1]).write_bytes(b"delta package")
                return build.subprocess.CompletedProcess(command, 0, stdout="", stderr="")
            with mock.patch.object(build, "detect_ota_layout", return_value=("delta", 0x2000)), \
                 mock.patch.object(build, "board_macro_optional", side_effect=lambda key: {"FLASH_ERASE_SIZE": 0x800, "SLOT_A_SIZE": 0x74000}[key]), \
                 mock.patch.object(build, "build", side_effect=configured_build), \
                 mock.patch.object(build, "sign_application_image", return_value=False), \
                 mock.patch.object(build.subprocess, "run", side_effect=delta) as called:
                artifact, address = build.select_artifact(build_dir, "ota")
            self.assertEqual(called.call_count, 1)
            self.assertEqual(artifact.read_bytes(), b"delta package")
            self.assertEqual(address, "")
            self.assertFalse((build_dir / ".FlightComputer26.ota-base.launchcore.img").exists())


    def test_default_test_prerequisite_failure_stops_before_native_discovery(self):
        def fail(project):
            self.assertEqual(project,build.PROJECT)
            raise RuntimeError('precise SDK setup failure')
        with mock.patch('runpy.run_path',return_value={'prepare_native_sdk':fail}), \
             mock.patch.object(build.subprocess,'run') as native, \
             mock.patch.object(build,'run_gtests') as gtests:
            with self.assertRaisesRegex(RuntimeError,'Host SDK native prerequisite failed'):
                build.run_tests([])
        native.assert_not_called()
        gtests.assert_not_called()

    def test_full_cli_preserves_allocator_store_and_selected_build_for_every_stage(self):
        import os
        import sys
        from sim import run_full
        with tempfile.TemporaryDirectory() as directory, contextlib.chdir(Path.cwd()):
            root = Path(directory)
            commands = []
            stages=[]
            def prepare(project):
                self.assertEqual(project,root)
                stages.append('sdk')
            def unit_run(*args,**kwargs):
                self.assertEqual(stages,['sdk'])
                stages.append('python')
                return build.subprocess.CompletedProcess(args[0],0)
            with contextlib.redirect_stdout(io.StringIO()), \
                 mock.patch.object(build, "PROJECT", root), \
                 mock.patch.object(build, "BUILDDIR", root / "build"), \
                 mock.patch.object(sys, "argv", ["build.py", "--build-subdir", "Selected_Test", "test", "--all", "--full", "--release", "--allocator", "tlsf", "--packet-store", "compact", "--watchdog", "--sedsnet-ref", "dev", "--no-gps"]), \
                 mock.patch.dict(os.environ, {}, clear=False), \
                 mock.patch("runpy.run_path", return_value={"prepare_native_sdk":prepare}), \
                 mock.patch.object(build.subprocess, "run", side_effect=unit_run), \
                 mock.patch.object(build, "run_gtests"), \
                 mock.patch.object(build, "run", side_effect=commands.append), \
                 mock.patch.object(build, "select_artifact") as artifact, \
                 mock.patch.object(run_full, "require_docker", return_value="docker"), \
                 mock.patch.object(run_full, "run_full_simulation") as standalone, \
                 mock.patch.object(run_full, "run_memory_profile") as memory, \
                 mock.patch.object(run_full, "run_unacknowledged_can_simulation") as disconnected, \
                 mock.patch.object(run_full, "run_network_simulation") as network:
                build.main()
            self.assertEqual(stages,['sdk','python'])
            self.assertEqual(len(commands), 2, "factory and OTA must both use the selected build configuration")
            for command in commands:
                self.assertIn("-DTELEMETRY_USE_TLSF=ON", command)
                self.assertIn("-DSEDSNET_COMPACT_PACKET_STORE=ON", command)
                self.assertIn("-DENABLE_BOARD_WATCHDOG=ON", command)
                self.assertIn("-DSEDSNET_GIT_REF=dev", command)
                self.assertIn("-DEXTERNAL_GPS=OFF", command)
                # Simulator images never share a folder with flight builds.
                self.assertEqual(command[command.index("-B") + 1], str(root / "build/Selected_Test-SimTest"))
            self.assertEqual([call.args[:2] for call in artifact.call_args_list],
                             [(root / "build/Selected_Test-SimTest", "factory"), (root / "build/Selected_Test-SimTest", "ota")])
            for command in commands:
                # Simulator qualification signs with a throwaway key, never the team key.
                self.assertIn("-DLAUNCHCORE_SIGNING=ON", command)
                self.assertIn("-DLAUNCHCORE_SIGNING_TEST_KEY=ON", command)
            for stage in [standalone, memory, disconnected, network]:
                self.assertEqual(stage.call_count, 1)
                self.assertEqual(stage.call_args.args[1:], (root, "stm32h5", "Selected_Test-SimTest"))


if __name__ == "__main__":
    unittest.main()
