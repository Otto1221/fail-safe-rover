/* Blocking lock: park waiters on this lock's FIFO queue.
 * Unlock hands the lock directly to the first waiter.
 * Call these functions from process code with interrupts enabled.
 */

#include "lock.h"

void l_init(lock_t *l) {
    l->locked = 0;
    l->waiting.head = NULL;
}

void l_lock(lock_t *l) {
    __disable_irq();

    if (!l->locked) {

        l->locked = 1;
        __enable_irq();
        return;
    }

    current_process_p->blocked = 1;
    enqueue(current_process_p, &l->waiting);

    process_blocked();
}

void l_unlock(lock_t *l) {
    process_t *next;

    __disable_irq();

    next = dequeue(&l->waiting);
    if (next != NULL) {

        next->blocked = 0;
        enqueue(next, &process_queue);
    } else {

        l->locked = 0;
    }

    __enable_irq();

}
