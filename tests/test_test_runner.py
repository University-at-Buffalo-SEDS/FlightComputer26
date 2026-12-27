import contextlib
import io
import os
import sys
import tempfile
import unittest
from unittest import mock
from pathlib import Path

import build


class TestRunnerReportingTests(unittest.TestCase):
    def test_success_summary_is_explicit(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            build.print_test_summary([
                ("Python unit tests", "PASS"),
                ("GoogleTest unit tests", "PASS"),
            ])
        self.assertIn("All 2 test stages passed", output.getvalue())

    def test_failed_stage_has_actionable_help(self):
        results = []

        def fail():
            raise RuntimeError("compiler rejected test source")

        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            with self.assertRaises(RuntimeError) as raised:
                build.run_test_stage(results, "GoogleTest unit tests", fail)
        self.assertEqual(results, [("GoogleTest unit tests", "FAIL")])
        self.assertIn("Possible solutions", str(raised.exception))
        self.assertIn("C++17 compiler", str(raised.exception))

    def test_ctest_zero_test_guard_is_enabled(self):
        source = Path(build.__file__).read_text(encoding="utf-8")
        self.assertIn("--no-tests=error", source)

    def test_panic_match_is_production_code(self):
        root = Path(build.__file__).resolve().parent
        cmake = (root / "CMakeLists.txt").read_text(encoding="utf-8")
        hooks = (root / "Core" / "Src" / "fchooks.c").read_text(encoding="utf-8")
        self.assertIn("Core/Src/panic_match.c", cmake)
        self.assertIn("fc_panic_message_contains", hooks)




class DaqObserverCadenceTests(unittest.TestCase):
    def test_current_and_legacy_observer_environment_matches_log_assertion(self):
        from sim import run_full
        with mock.patch.dict(run_full.os.environ, {}, clear=True):
            current = run_full.daq_loadcell_observer_config()
        self.assertEqual(current["environment"], {"GS_SIM_DAQ_LOADCELL_HZ": "40"})
        self.assertIn("40 Hz", current["assertion"]["name"])
        self.assertEqual(current["assertion"]["contains"],
                         "full-bay DAQ raw loadcell 40 Hz stream reached GroundStation")
        for rate in (1, 250, 1000):
            with self.subTest(rate=rate), mock.patch.dict(
                run_full.os.environ, {"SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ": str(rate)}, clear=True
            ):
                legacy = run_full.daq_loadcell_observer_config()
                self.assertEqual(legacy["environment"], {"GS_SIM_DAQ_LOADCELL_HZ": str(rate)})
                self.assertIn(f"{rate} Hz", legacy["assertion"]["name"])
                self.assertIn(f"{rate} Hz", legacy["assertion"]["contains"])
                self.assertEqual(legacy["assertion"]["node"], "groundstation")

    def test_invalid_rate_fails_before_docker_readiness_or_network_work(self):
        from sim import run_full
        for value in ("", "0", "-1", "1001", "40.0", "nan", "inf", "bad"):
            with self.subTest(value=value), mock.patch.dict(
                run_full.os.environ, {"SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ": value}, clear=True
            ), mock.patch.object(run_full.shutil, "which") as which, mock.patch.object(
                run_full.subprocess, "run"
            ) as execute:
                with self.assertRaisesRegex(RuntimeError, "SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ"):
                    run_full.require_docker()
                which.assert_not_called()
                execute.assert_not_called()
                with mock.patch.object(run_full, "require_docker") as ready:
                    with self.assertRaisesRegex(RuntimeError, "SEDS_FIRMWARE_SIM_DAQ_LOADCELL_HZ"):
                        run_full.run_network_simulation(mock.Mock(), Path("/board"), "stm32g4")
                    ready.assert_not_called()


class NetworkSimulationBuildTypeTests(unittest.TestCase):
    def test_network_nodes_build_release_whatever_the_build_subdirectory(self):
        # Every node boots from its default Release_Script artifacts, so a
        # test run with a custom --build-subdir must still build Release.
        from sim import run_full

        class StopAfterBuilds(Exception):
            pass

        commands = []

        def record(command, *args, **kwargs):
            commands.append([str(part) for part in command])
            return mock.Mock(returncode=0)

        repositories = ["RFBoard26", "PowerBoard26", "FlightComputer26",
                        "gateway-board26", "ActuatorBoard26", "ValveBoard26",
                        "DAQ-Board"]
        repo_root = Path(run_full.__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as suite:
            for repository in repositories:
                (Path(suite) / repository / ".git").mkdir(parents=True)
            with mock.patch.dict(os.environ, {"SEDS_FIRMWARE_SIM_SUITE_ROOT": suite}), \
                    mock.patch.object(run_full, "require_docker", return_value="docker"), \
                    mock.patch.object(run_full, "resolve_simulator_image", return_value="image"), \
                    mock.patch.object(run_full.subprocess, "run", side_effect=record), \
                    mock.patch.object(run_full, "load_layout_for_build", side_effect=StopAfterBuilds):
                os.environ.pop("SEDS_FIRMWARE_SIM_SKIP_BUILD", None)
                with self.assertRaises(StopAfterBuilds):
                    run_full.run_network_simulation(mock.Mock(), repo_root, "stm32h5", "t_main")
        builds = [command for command in commands if command and command[0] == sys.executable]
        self.assertEqual(len(builds), len(repositories))
        for command in builds:
            with self.subTest(command=command):
                self.assertTrue({"--release", "release"} & set(command))
                self.assertFalse({"--debug", "debug"} & set(command))
        # This board's simulator image goes to its own folder, never build/Release.
        own = [command for command in builds if command[1] == str(repo_root / "build.py")]
        self.assertEqual(len(own), 1)
        self.assertEqual(own[0][own[0].index("--build-subdir") + 1], run_full.NETWORK_SIM_BUILD_SUBDIR)


if __name__ == "__main__":
    unittest.main()
