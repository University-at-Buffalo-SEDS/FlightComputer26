"""A wired factory flash erases both LaunchCore metadata pages, and the
persistent store unless asked to keep it.

Metadata (DAQ, 2026-11-30): the factory image's sequence-1 record in metadata0
lost to an older record left in metadata1, which named an image no longer in
the slot. Both metadata pages are erased on every factory flash; an
application-only flash erases neither (the bootloader adopts the new image).

The factory image ends before the LaunchCore store (0x0807C000), so a reflash
used to keep whatever the part held, including a store left mid-write or bytes
from an older layout that the strict reader refuses for good (the bench FC
refused every flight command). Erasing is the default; --keep-settings (legacy
token keep-settings) keeps the store. The tool says exactly what is wiped.
"""
import contextlib
import io
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import build  # noqa: E402

PERSIST_BASE = 0x0807C000
PERSIST_SIZE = 0x4000
METADATA0_BASE = 0x08078000  # metadata0, metadata1 and the store are adjacent
METADATA_SIZE = 0x4000


class FactoryFlashSettingsTests(unittest.TestCase):
    def plan(self, argv):
        args = build.make_parser().parse_args(argv)
        _, options = build.cli_build_options(args)
        with tempfile.TemporaryDirectory() as directory:
            factory = Path(directory) / 'FlightComputer26.factory.bin'
            factory.write_bytes(b'\0' * 64)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                writes = build.factory_flash_writes(factory, build.FC_ADDR, options, Path(directory))
            erase = [(path, address) for path, address in writes if int(address, 16) == METADATA0_BASE]
            data = erase[0][0].read_bytes() if erase else None
            return writes, erase, data, out.getvalue()

    def test_default_factory_flash_erases_the_store_and_says_what_is_lost(self):
        for method in ('stm32prog-cli', 'st-flash', 'dfu'):
            with self.subTest(method=method):
                writes, erase, data, text = self.plan(['flash', '--release', '--method', method])
                self.assertEqual(len(erase), 1)
                self.assertEqual(data, b'\xff' * (METADATA_SIZE + PERSIST_SIZE))
                self.assertEqual(writes[0][1], hex(METADATA0_BASE), 'erase before the image boots')
                for wiped in ('boot identity', 'recovery floor', 'PENDING Stop hold', 'flight state',
                              'underglow', 'buzzer', '--keep-settings'):
                    self.assertIn(wiped, text)

    def test_keep_settings_and_non_factory_images_leave_the_store(self):
        _, erase, data, text = self.plan(['flash', '--release', '--keep-settings'])
        self.assertEqual(len(erase), 1)
        self.assertEqual(data, b'\xff' * METADATA_SIZE, 'metadata only: the store is kept')
        self.assertIn('kept', text)
        writes, erase, _, _ = self.plan(['flash', '--release', '--image', 'firmware'])
        self.assertEqual(erase, [], 'an application-only flash never erases metadata')
        self.assertEqual(len(writes), 1)
        preset, options = build.parse(['release', 'factory', 'flash-st', 'keep-settings'])
        self.assertTrue(options['keep-settings'])

    def test_every_programmer_writes_the_erase_image(self):
        with tempfile.TemporaryDirectory() as directory:
            factory = Path(directory) / 'f.bin'
            factory.write_bytes(b'\0')
            for key in ('flash-st', 'flash-stlink', 'flash-dfu'):
                options = {name: False for name in build.ALL_OPTIONS}
                options[key] = True
                options['image'] = 'factory'
                commands = []
                with mock.patch.object(build, 'require_tool', side_effect=lambda name: name), \
                     mock.patch.object(build, 'verify_stm32_target'), \
                     mock.patch.object(build, 'run', side_effect=commands.append), \
                     mock.patch.object(build, 'run_dfu', side_effect=commands.append), \
                     contextlib.redirect_stdout(io.StringIO()):
                    build.flash(factory, build.FC_ADDR, options, Path(directory))
                flat = ' '.join(' '.join(c) for c in commands)
                block = f'factory-erase-{METADATA0_BASE:08x}.bin'
                with self.subTest(key=key):
                    self.assertIn(block, flat)
                    self.assertTrue(flat.index(block) < flat.index('f.bin'))
                    if key == 'flash-st':
                        erase = commands[0][commands[0].index('-e'):commands[0].index('-w')]
                        self.assertEqual(erase, ['-e', '60', '61', '62', '63'])


class LaunchCoreFlashFixesTests(unittest.TestCase):
    ROOT = Path(__file__).resolve().parents[1]

    def test_flash_layout_module_is_launchcores(self):
        ours = (self.ROOT / 'cmake/launchcore_flash_layout.py').read_bytes()
        for upstream in sorted([*self.ROOT.glob('build/**/_deps/sedslaunchcore-src/tools/launchcore_flash_layout.py'),
                               *self.ROOT.glob('.deps/launchcore-*/tools/launchcore_flash_layout.py')]):
            with self.subTest(upstream=str(upstream)):
                self.assertEqual(ours, upstream.read_bytes())

    def test_factory_image_covers_both_metadata_pages(self):
        cmake = (self.ROOT / 'cmake/launchcore_stm32.cmake').read_text()
        self.assertIn('--metadata1-base "${_launchcore_metadata1_base}"', cmake)
        self.assertIn('--metadata-size "${_launchcore_metadata_size}"', cmake)

    def test_bootloader_tick_is_a_clock(self):
        platform = (self.ROOT / 'Bootloader/platform.c').read_text()
        self.assertIn('launchcore_dwt_init();', platform)
        self.assertIn('return launchcore_dwt_millis(SystemCoreClock);', platform)
        self.assertNotIn('tick++', platform)


if __name__ == '__main__':
    unittest.main()
