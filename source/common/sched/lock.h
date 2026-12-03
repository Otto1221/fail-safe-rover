/* Shared lock type for both implementations.
 * locked: 0 = free, 1 = held.
 * waiting: FIFO queue used by the blocking implementation.
 */

#ifndef __LOCK_H_INCLUDED__
#define __LOCK_H_INCLUDED__

#include "3140_concur.h"

typedef struct lock_ {
    volatile int locked;
    process_queue_t waiting;
} lock_t;

void l_init(lock_t* l);

void l_lock(lock_t* l);

void l_unlock(lock_t* l);

#endif
