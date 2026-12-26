#include "board_config.h"
#include "launchcore/storage.h"
#include "stm32h5xx_hal.h"
#include <stdint.h>
#include <string.h>
static const launchcore_storage_layout_t layout = {
    .slot_a_base = BOARD_SLOT_A_BASE, .slot_a_size = BOARD_SLOT_A_SIZE,
    .slot_b_base = BOARD_DELTA_BASE, .slot_b_size = BOARD_DELTA_SIZE,
    .slot_b_is_delta = true,
    .metadata0_base = BOARD_METADATA0_BASE, .metadata1_base = BOARD_METADATA1_BASE,
    .metadata_size = LAUNCHCORE_FLASH_ERASE_SIZE,
    .bootloader_base = LAUNCHCORE_INTERNAL_FLASH_BASE,
    .bootloader_size = LAUNCHCORE_BOOTLOADER_SIZE,
    .persistent_data_base = BOARD_PERSIST_BASE, .persistent_data_size = BOARD_PERSIST_SIZE,
    .persistent_data_erase_size = LAUNCHCORE_FLASH_ERASE_SIZE,
    .persistent_data_write_size = BOARD_FLASH_WRITE_ALIGNMENT,
    .slot_erase_size = LAUNCHCORE_FLASH_ERASE_SIZE, .supports_xip = true
};
static bool within(uint32_t a,uint32_t n,uint32_t b,uint32_t s){return n<=s&&a>=b&&a-b<=s-n;}
static bool writable(uint32_t a,uint32_t n){return within(a,n,layout.slot_a_base,layout.slot_a_size)||within(a,n,layout.slot_b_base,layout.slot_b_size)||within(a,n,layout.metadata0_base,layout.metadata_size)||within(a,n,layout.metadata1_base,layout.metadata_size)||within(a,n,layout.persistent_data_base,layout.persistent_data_size);}
static launchcore_storage_status_t init(void){return LAUNCHCORE_STORAGE_OK;}
static void sector(uint32_t a,uint32_t *bank,uint32_t *number){if(a>=FLASH_BASE+FLASH_BANK_SIZE){*bank=FLASH_BANK_2;*number=(a-FLASH_BASE-FLASH_BANK_SIZE)/FLASH_SECTOR_SIZE;}else{*bank=FLASH_BANK_1;*number=(a-FLASH_BASE)/FLASH_SECTOR_SIZE;}}
#ifdef BOARD_STORE_ECC_READS
/* Application only (the bootloader never reads the store). A power loss while
 * a store quadword is programmed can leave one that fails the flash ECC check
 * (RM0481 FLASH_ECCDETR.ECCD). Reading it raises NMI; NMI_Handler asks
 * storage_ecc_fault() first. In a store read such a quadword reads as zero,
 * so LaunchCore sees damage (the boot repair drops a torn record), never a
 * hang. An erased-looking quadword the ECC had to correct (one programmed
 * bit, FLASH_ECCCORR.ECCC) cannot be programmed either and also reads as zero.
 * The store is non-cacheable (MPU_Config), so every read reaches the flash.
 * Flags: ECCC/ECCD record a new error only while clear, and a quadword still
 * in the flash read buffer is not checked again, so each read first reads
 * another store quadword, then clears both flags, with interrupts off. A
 * correction counts only at the store word being read. A double error in user
 * flash during the read counts wherever the flash says it is: a wrong address
 * format must not turn a store fault into a reset loop, and a lasting double
 * error in code flash loops whatever this handler does. */
volatile uint32_t g_store_ecc_faults __attribute__((used));    /* quadwords read as damaged */
volatile uint32_t g_store_ecc_detection __attribute__((used)); /* FLASH_ECCDETR of the last store double error */
volatile uint32_t g_store_ecc_foreign __attribute__((used));   /* double errors outside user flash during a store read */
volatile uint32_t g_store_ecc_addr_mismatch __attribute__((used)); /* store double errors reported at another address */
static volatile uint8_t store_read;
static volatile uint32_t store_late; /* a counted store double error whose NMI has not come */
static volatile uint32_t store_addr; /* the store quadword being read */
static volatile bool store_ecc;
#define STORE_ECC_OTHER_AREA (FLASH_ECCR_OBK_ECC | FLASH_ECCR_DATA_ECC | FLASH_ECCR_SYSF_ECC | FLASH_ECCR_OTP_ECC)
#define STORE_ECC_AREA (STORE_ECC_OTHER_AREA | FLASH_ECCR_BK_ECC)
static uint32_t flash_load32(uint32_t a) { return *(const volatile uint32_t *)(uintptr_t)a; }
/* ECCCORR/ECCDETR name the failing 128-bit word: bank 2 user area (BK_ECC
 * only) and ADDR_ECC = word index in the bank (as HAL_FLASHEx_GetEccInfo). */
static bool ecc_at(uint32_t reg, uint32_t a)
{
    return (reg & STORE_ECC_AREA) == FLASH_ECCR_BK_ECC &&
        FLASH_BASE + FLASH_BANK_SIZE + ((reg & FLASH_ECCR_ADDR_ECC) << 4) == a;
}
/* A double error in user flash while a store word is read: the store word is
 * damaged. The address is only checked to count a mismatch. */
static void store_double(uint32_t detection)
{
    g_store_ecc_detection = detection;
    if (!ecc_at(detection, store_addr)) ++g_store_ecc_addr_mismatch;
    store_ecc = true;
}
/* Called first by NMI_Handler. True for a double error in user flash during a
 * store read, or for the late NMI of one the reader already counted. Anything
 * else (OTP, OBK, system or high-cycle data flash, or no store read) stays a
 * foreign NMI. */
bool storage_ecc_fault(void)
{
    const uint32_t detection = FLASH->ECCDETR;
    if ((detection & FLASH_ECCR_ECCD) == 0U) {
        if (store_late == 0U) return false;
        store_late = 0U;
        return true;
    }
    if (store_read == 0U || (detection & STORE_ECC_OTHER_AREA) != 0U) return false;
    FLASH->ECCDETR = FLASH_ECCR_ECCD; /* write 1 to clear */
    store_double(detection);
    return true;
}
/* The NMI follows the load within a few cycles. Wait for it, bounded. A store
 * double error the NMI did not take in time is counted here, and its NMI, if
 * it comes before this store word read ends, is recognised (store_late). Any
 * other one is cleared so the flags can record the next error; its NMI takes
 * the foreign path. */
static void ecc_settle(void)
{
    for (unsigned i = 0U; i < 64U && (FLASH->ECCDETR & FLASH_ECCR_ECCD) != 0U; ++i) __NOP();
    const uint32_t detection = FLASH->ECCDETR;
    if ((detection & FLASH_ECCR_ECCD) == 0U) return;
    FLASH->ECCDETR = FLASH_ECCR_ECCD;
    if ((detection & STORE_ECC_OTHER_AREA) == 0U) { store_double(detection); store_late = 1U; }
    else ++g_store_ecc_foreign;
}
static void store_quad(uint32_t a, uint32_t word[4])
{
    const uint32_t masked = __get_PRIMASK();
    __disable_irq();
    store_late = 0U; /* a late NMI that never came does not swallow a later one */
    store_addr = a ^ 16U; /* another store quadword into the read buffer */
    store_read = 1U;
    (void)flash_load32(store_addr);
    __DSB();
    ecc_settle();
    FLASH->ECCCORR = (FLASH->ECCCORR & FLASH_ECCR_ECCIE) | FLASH_ECCR_ECCC;
    store_addr = a;
    store_ecc = false;
    for (unsigned i = 0U; i < 4U; ++i) word[i] = flash_load32(a + 4U * i);
    __DSB();
    __ISB();
    ecc_settle();
    const uint32_t correction = FLASH->ECCCORR;
    const bool corrected = (correction & FLASH_ECCR_ECCC) != 0U && ecc_at(correction, a);
    FLASH->ECCCORR = (correction & FLASH_ECCR_ECCIE) | FLASH_ECCR_ECCC;
    const bool erased = (word[0] & word[1] & word[2] & word[3]) == UINT32_MAX;
    const bool damaged = store_ecc || (erased && corrected);
    store_read = 0U;
    __set_PRIMASK(masked);
    store_late = 0U; /* any NMI of this read has been taken by now */
    if (damaged) { word[0] = word[1] = word[2] = word[3] = 0U; ++g_store_ecc_faults; }
}
static void store_copy(uint32_t a, void *data, uint32_t n)
{
    uint8_t *out = data;
    for (uint32_t done = 0U, take; done < n; done += take) {
        const uint32_t skip = (a + done) & 15U;
        uint32_t word[4];
        store_quad(a + done - skip, word);
        take = 16U - skip;
        if (take > n - done) take = n - done;
        memcpy(out + done, (const uint8_t *)word + skip, take);
    }
}
#endif
/* H5 caches reads from internal flash. Disable it before modifying flash;
 * disabling invalidates stale lines. Restore the caller's original state on
 * every exit, including unlock/program failures. */
static launchcore_storage_status_t erase(uint32_t a, uint32_t n)
{
    if (!n || a % FLASH_SECTOR_SIZE || n % FLASH_SECTOR_SIZE || !writable(a, n))
        return LAUNCHCORE_STORAGE_ERR_RANGE;
    const uint32_t cached = HAL_ICACHE_IsEnabled();
    if (cached && HAL_ICACHE_Disable() != HAL_OK) return LAUNCHCORE_STORAGE_ERR_ERASE;
    launchcore_storage_status_t status = LAUNCHCORE_STORAGE_ERR_ERASE;
    if (HAL_FLASH_Unlock() == HAL_OK) {
        status = LAUNCHCORE_STORAGE_OK;
        for (uint32_t p = a; p < a + n; p += FLASH_SECTOR_SIZE) {
            FLASH_EraseInitTypeDef e = {.TypeErase = FLASH_TYPEERASE_SECTORS, .NbSectors = 1};
            uint32_t error;
            sector(p, &e.Banks, &e.Sector);
            if (HAL_FLASHEx_Erase(&e, &error) != HAL_OK) {
                status = LAUNCHCORE_STORAGE_ERR_ERASE;
                break;
            }
        }
        (void)HAL_FLASH_Lock();
    }
    if (cached && HAL_ICACHE_Enable() != HAL_OK) status = LAUNCHCORE_STORAGE_ERR_ERASE;
    return status;
}

/* Readback of a write. Store words go through the ECC-checked read. */
static bool written(uint32_t a, const void *data, uint32_t n)
{
#ifdef BOARD_STORE_ECC_READS
    if (within(a, n, layout.persistent_data_base, layout.persistent_data_size)) {
        const uint8_t *expected = data;
        for (uint32_t done = 0U, take; done < n; done += take) {
            uint8_t got[16];
            take = n - done > sizeof got ? sizeof got : n - done;
            store_copy(a + done, got, take);
            if (memcmp(got, expected + done, take)) return false;
        }
        return true;
    }
#endif
    return !memcmp((const void *)(uintptr_t)a, data, n);
}
static launchcore_storage_status_t write_data(uint32_t a, const void *data, uint32_t n)
{
    if (!data || !n || (a & 15u) || !writable(a, n)) return LAUNCHCORE_STORAGE_ERR_RANGE;
    const uint32_t cached = HAL_ICACHE_IsEnabled();
    if (cached && HAL_ICACHE_Disable() != HAL_OK) return LAUNCHCORE_STORAGE_ERR_WRITE;
    launchcore_storage_status_t status = LAUNCHCORE_STORAGE_ERR_WRITE;
    if (HAL_FLASH_Unlock() == HAL_OK) {
        const uint8_t *src = data;
        status = LAUNCHCORE_STORAGE_OK;
        for (uint32_t o = 0; o < n; o += 16) {
            uint32_t words[4] = {UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX};
            const uint32_t take = n - o > 16 ? 16 : n - o;
            memcpy(words, src + o, take);
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, a + o, (uint32_t)(uintptr_t)words) != HAL_OK) {
                status = LAUNCHCORE_STORAGE_ERR_WRITE;
                break;
            }
        }
        (void)HAL_FLASH_Lock();
        /* Verify while cache is disabled, before restoring normal execution. */
        if (status == LAUNCHCORE_STORAGE_OK && !written(a, data, n))
            status = LAUNCHCORE_STORAGE_ERR_VERIFY;
    }
    if (cached && HAL_ICACHE_Enable() != HAL_OK) status = LAUNCHCORE_STORAGE_ERR_WRITE;
    return status;
}
static launchcore_storage_status_t read_data(uint32_t a,void *data,uint32_t n){if(!data||!within(a,n,LAUNCHCORE_INTERNAL_FLASH_BASE,LAUNCHCORE_INTERNAL_FLASH_SIZE))return LAUNCHCORE_STORAGE_ERR_RANGE;
#ifdef BOARD_STORE_ECC_READS
if(within(a,n,layout.persistent_data_base,layout.persistent_data_size)){store_copy(a,data,n);return LAUNCHCORE_STORAGE_OK;}
#endif
memcpy(data,(const void *)(uintptr_t)a,n);return LAUNCHCORE_STORAGE_OK;}
static launchcore_storage_status_t mapped(void){return LAUNCHCORE_STORAGE_OK;}static bool executable(uint32_t a){return a>=BOARD_VECTOR_TABLE&&a<BOARD_SLOT_A_BASE+BOARD_SLOT_A_SIZE;}static const launchcore_storage_layout_t *get_layout(void){return &layout;}
const launchcore_storage_driver_t launchcore_board_storage_driver={.init=init,.erase=erase,.write=write_data,.read=read_data,.enable_memory_mapped=mapped,.is_executable_addr=executable,.layout=get_layout};
