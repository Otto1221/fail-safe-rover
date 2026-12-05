/* Based on the supplied process_ref.c by Nils Napp, Cornell University.
 * Lab 4 change: save blocked processes without adding them to the ready queue.
 */

#include <stdlib.h>
#include "3140_concur.h"

static void process_free(process_t *proc) {
    process_stack_free(proc->orig_sp, proc->n);
    free(proc);
}

void process_start (void) {
    SIM->SCGC6 |= SIM_SCGC6_PIT_MASK;
    PIT->MCR = 0;
    PIT->CHANNEL[0].LDVAL = 150000;
    NVIC_EnableIRQ(PIT_IRQn);

    if(is_empty(&process_queue)) return;

    process_begin();
}

int process_create (void (*f)(void), int n) {
    unsigned int *sp = process_stack_init(f, n);
    if (!sp) return -2;

    process_t *proc = (process_t*) malloc(sizeof(process_t));
    if (!proc) {
        process_stack_free(sp, n);
        return -1;
    }

    proc->sp = proc->orig_sp = sp;
    proc->n = n;
    proc->blocked = 0;

    enqueue(proc,&process_queue);

    return 0;
}

unsigned int * process_select (unsigned int * cursp) {

    if (cursp) {

        current_process_p->sp = cursp;
        if (!current_process_p->blocked) {
            enqueue(current_process_p,&process_queue);
        }
    } else {

        if (current_process_p) {
            process_free(current_process_p);
        }
    }

    current_process_p = dequeue(&process_queue);

    if (current_process_p) {

        return current_process_p->sp;
    } else {

        return NULL;
    }
}
