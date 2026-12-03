#ifndef CLOCK_H
#define CLOCK_H

/* Switch from the reset clock (internal ~21 MHz FLL) to the 8 MHz crystal + PLL:
 * 48 MHz core, 24 MHz bus (see config.h for the full tree).
 * Call once, first thing in main().
 * Returns 0 on success. On a timeout it returns -1..-5 (which wait failed) and
 * the board keeps running on whatever clock it reached, so UART baud will be wrong. */
int clock_init(void);

#endif /* CLOCK_H */
