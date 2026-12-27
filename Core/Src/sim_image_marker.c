/* Core/Src/sim_image_marker.c
 *
 * Linked only into SEDS_FIRMWARE_SIM_TEST builds (application and
 * bootloader), never into flight or bench images. Simulator builds trust a
 * throwaway signing key, so build.py refuses to flash or package any image
 * that carries this string (build.py SIM_TEST_IMAGE_MARKER). The string is in
 * the binary, so a copied .bin is still caught without its CMake cache.
 */

#ifndef SEDS_FIRMWARE_SIM_TEST
#error "sim_image_marker.c belongs only in SEDS_FIRMWARE_SIM_TEST builds"
#endif

__attribute__((used))
const char seds_sim_test_image_marker[] = "SEDS-SIM-TEST-IMAGE:NEVER-FLASH";
