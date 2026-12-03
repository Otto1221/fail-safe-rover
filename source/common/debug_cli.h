#ifndef DEBUG_CLI_H
#define DEBUG_CLI_H

/* Line-based debug CLI on UART0. Replies "OK ..." or "ERR ...".
 * Commands are case-insensitive (the line is upper-cased before matching).
 *
 * Step 1 commands:
 *   PING          -> OK PONG
 *   GET MS        -> OK ms=<milliseconds since boot>
 *   ECHO <text>   -> OK <TEXT>
 */
void debug_cli_init(void);   /* prints the first prompt */
void debug_cli_poll(void);   /* call often from the main loop; never blocks on input */

#endif /* DEBUG_CLI_H */
