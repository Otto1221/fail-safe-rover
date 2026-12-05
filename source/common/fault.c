/* fault.c - see fault.h. No peripheral registers: just a RAM ring. */
#include "fault.h"

#define FAULT_MAGIC 0x464C5447u   /* "FLTG" */

/* MCUXpresso's generated linker script has a NOLOAD ".noinit" section in SRAM
 * (Debug/kl46_rover_Debug.ld): the startup code neither copies nor zeroes it. */
#if defined(__arm__)
#define NOINIT __attribute__((section(".noinit")))
#else
#define NOINIT   /* host build: plain RAM */
#endif

typedef struct {
    uint8_t  code;
    uint32_t ms;
} fault_entry_t;

typedef struct {
    uint32_t magic;
    uint32_t head;                 /* next slot to write */
    uint32_t count;                /* entries stored, max FAULT_LOG_SIZE */
    fault_entry_t entry[FAULT_LOG_SIZE];
    uint32_t magic_end;            /* second copy: catches a half-written header */
} fault_store_t;

static NOINIT fault_store_t store;

void fault_clear(void)
{
    store.head = 0u;
    store.count = 0u;
    store.magic = FAULT_MAGIC;
    store.magic_end = FAULT_MAGIC;
}

bool fault_init(void)
{
    if (store.magic == FAULT_MAGIC && store.magic_end == FAULT_MAGIC
        && store.head < FAULT_LOG_SIZE && store.count <= FAULT_LOG_SIZE) {
        return true;               /* survived a reset */
    }
    fault_clear();                 /* power-on: RAM held garbage */
    return false;
}

void fault_log(uint8_t code, uint32_t ms)
{
    store.entry[store.head].code = code;
    store.entry[store.head].ms = ms;
    store.head = (store.head + 1u) % FAULT_LOG_SIZE;
    if (store.count < FAULT_LOG_SIZE) {
        store.count++;
    }
}

uint8_t fault_recent(uint8_t *codes, uint8_t max)
{
    uint8_t n = 0;
    uint32_t idx = store.head;
    while (n < max && n < store.count) {
        idx = (idx + FAULT_LOG_SIZE - 1u) % FAULT_LOG_SIZE;   /* step back to the newest unread */
        codes[n++] = store.entry[idx].code;
    }
    return n;
}
