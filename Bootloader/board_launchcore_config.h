#pragma once
/*
 * LaunchCore configuration of the FC (LAUNCHCORE_CONFIG_FILE): included first
 * by launchcore/config.h in the bootloader and in the application.
 */

/* Raised with every bootloader release so a bundle carrying it is installed.
 * Boards flashed before LaunchCore 4 run version 1 (the LaunchCore default). */
/* 2 was LaunchCore 4.0.0; 3 is 4.1.0 (flash ECC handling in the bootloader). */
#define LAUNCHCORE_BOOTLOADER_VERSION 3u

/* One bootloader (LaunchCore 4 opt-out). Two copies need a never-updated first
 * stage sector plus two copies of the ~15.6 KB signing bootloader, about
 * 40 KiB instead of the 16 KiB region, and the application slot has about
 * 14 KB free. The flash layout stays as it is. */
#define LAUNCHCORE_BOOTLOADER_COPIES 0
