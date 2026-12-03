/* Spin lock: disable interrupts only while checking/updating the lock.
 * Enable interrupts between attempts so the holder can be scheduled.
 */

#include "lock.h"

void l_init(lock_t *l) {
    l->locked = 0;
    l->waiting.head = NULL;
}

void l_lock(lock_t *l) {
    while (1) {
        __disable_irq();
        if (!l->locked) {

            l->locked = 1;
            __enable_irq();
            return;
        }

        __enable_irq();
    }
}

void l_unlock(lock_t *l) {
    __disable_irq();
    l->locked = 0;
    __enable_irq();
}
