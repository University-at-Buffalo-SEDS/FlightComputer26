"""The board's peripheral kernel clocks go through board_rcc_periph_clk_config
(Core/Src/board_rcc_periph.c) instead of HAL_RCCEx_PeriphCLKConfig, which
keeps about 2.4 KB of branches for peripherals the board never clocks.

Guards: the CubeMX call sites are renamed in preserved USER CODE blocks; they
select only peripherals and clock sources the copy handles; and each copied
block issues the HAL's register macros in the HAL's order (PLL3 left out)."""
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HAL = ROOT / 'Drivers/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_rcc_ex.c'
BOARD = ROOT / 'Core/Src/board_rcc_periph.c'
CALLERS = (ROOT / 'Core/Src/main.c', ROOT / 'Core/Src/stm32h5xx_hal_msp.c')
SUPPORTED = ('CKPER', 'SDMMC1', 'SPI1', 'FDCAN', 'USB')
TOKEN = re.compile(r'__HAL_RCC_\w+|RCCEx_PLL\d_Config|board_rcc_pll2_config|case \w+')


def user_block(source: str, name: str) -> str:
    match = re.search(rf'/\* USER CODE BEGIN {name} \*/(.*?)/\* USER CODE END {name} \*/', source, re.S)
    assert match, f'missing USER CODE block {name}'
    return match.group(1)


def selection_block(source: str, periph: str) -> str:
    start = source.index(f'& RCC_PERIPHCLK_{periph}) == RCC_PERIPHCLK_{periph})')
    depth, i = 0, source.index('{', start)
    while True:
        depth += {'{': 1, '}': -1}.get(source[i], 0)
        if depth == 0:
            return source[start:i]
        i += 1


def function_body(source: str, signature: str) -> str:
    start = source.index(signature)
    return source[start:source.index('\n}\n', start)]


def tokens(text: str) -> list:
    out = []
    for line in text.splitlines():
        if 'PLL3' in line:  # the copy leaves every PLL3 source out
            continue
        out += [t.replace('RCCEx_PLL2_Config', 'board_rcc_pll2_config') for t in TOKEN.findall(line)]
    return out


class RccPeriphClockTests(unittest.TestCase):
    def setUp(self):
        self.hal = HAL.read_text(encoding='utf-8')
        self.board = BOARD.read_text(encoding='utf-8')

    def test_cubemx_call_sites_are_renamed_in_preserved_blocks(self):
        for path in CALLERS:
            includes = user_block(path.read_text(encoding='utf-8'), 'Includes')
            self.assertIn('#include "board_rcc_periph.h"', includes, path.name)
            self.assertIn('#define HAL_RCCEx_PeriphCLKConfig board_rcc_periph_clk_config', includes, path.name)
        self.assertIn('Core/Src/board_rcc_periph.c', (ROOT / 'CMakeLists.txt').read_text(encoding='utf-8'))

    def test_board_selects_only_supported_peripherals_and_sources(self):
        cases = set(re.findall(r'case (\w+):', self.board))
        for path in CALLERS:
            source = path.read_text(encoding='utf-8')
            for value in re.findall(r'PeriphClkInitStruct\.PeriphClockSelection\s*=\s*([^;]+);', source):
                for name in re.findall(r'RCC_PERIPHCLK_(\w+)', value):
                    self.assertIn(name, SUPPORTED, f'{path.name}: {name} needs a copied HAL block')
            for field, value in re.findall(r'PeriphClkInitStruct\.(\w+)ClockSelection\s*=\s*(\w+);', source):
                if field not in ('Periph', 'Ckper'):  # CKPER writes its source without a switch
                    self.assertIn(value, cases, f'{path.name}: {field} source {value} is not handled')

    def test_copied_blocks_match_the_hal(self):
        for periph in SUPPORTED:
            self.assertEqual(tokens(selection_block(self.board, periph)),
                             tokens(selection_block(self.hal, periph)), periph)
        self.assertEqual(tokens(function_body(self.board, 'static HAL_StatusTypeDef board_rcc_pll2_config(')),
                         tokens(function_body(self.hal, 'static HAL_StatusTypeDef RCCEx_PLL2_Config(const RCC_PLL2InitTypeDef *pll2)\n')))
        self.assertIn('#define PLL2_TIMEOUT_VALUE     ((uint32_t)2U)', self.hal)
        self.assertIn('#define BOARD_PLL2_TIMEOUT_VALUE ((uint32_t)2U)', self.board)

    def test_other_selections_fail_loudly(self):
        body = function_body(self.board, 'HAL_StatusTypeDef board_rcc_periph_clk_config(')
        guard = body.index('& ~BOARD_RCC_PERIPHCLK_SUPPORTED) != 0U)')
        self.assertLess(guard, body.index('RCC_PERIPHCLK_CKPER'))
        self.assertIn('return HAL_ERROR;', body[guard:guard + 80])


if __name__ == '__main__':
    unittest.main()
