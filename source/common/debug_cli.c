/* debug_cli.c - line editor + command dispatch for the UART0 debug CLI. */
#include "debug_cli.h"
#include "uart0.h"
#include "timebase.h"

#define CLI_LINE_MAX 64u   /* longest command line, including the terminating 0 */

static char     line[CLI_LINE_MAX];
static uint32_t line_len;
static char     prev_char;

static void prompt(void)
{
    uart0_puts("> ");
}

static int str_equal(const char *a, const char *b)
{
    while (*a != '\0' && *a == *b) {
        a++;
        b++;
    }
    return *a == *b;
}

static int starts_with(const char *s, const char *prefix)
{
    while (*prefix != '\0') {
        if (*s++ != *prefix++) {
            return 0;
        }
    }
    return 1;
}

static char to_upper(char c)
{
    return (c >= 'a' && c <= 'z') ? (char)(c - 'a' + 'A') : c;
}

static void run_command(const char *cmd)
{
    if (cmd[0] == '\0') {
        return;                                    /* empty line: just reprint the prompt */
    }
    if (str_equal(cmd, "PING")) {
        uart0_puts("OK PONG\r\n");
    } else if (str_equal(cmd, "GET MS")) {
        uart0_puts("OK ms=");
        uart0_put_u32(millis());
        uart0_puts("\r\n");
    } else if (starts_with(cmd, "ECHO ")) {
        uart0_puts("OK ");
        uart0_puts(cmd + 5);
        uart0_puts("\r\n");
    } else {
        uart0_puts("ERR unknown_cmd=");
        uart0_puts(cmd);
        uart0_puts("\r\n");
    }
}

void debug_cli_init(void)
{
    line_len  = 0u;
    prev_char = '\0';
    prompt();
}

void debug_cli_poll(void)
{
    int c;
    while ((c = uart0_getc()) >= 0) {
        char ch = (char)c;

        /* Terminals send CR, Python usually sends LF, some send CR LF.
         * Treat any of them as one Enter. */
        if (ch == '\n' && prev_char == '\r') {
            prev_char = ch;
            continue;
        }
        prev_char = ch;

        if (ch == '\r' || ch == '\n') {
            uart0_puts("\r\n");
            line[line_len] = '\0';
            run_command(line);
            line_len = 0u;
            prompt();
        } else if (ch == '\b' || ch == 0x7F) {     /* Backspace or DEL */
            if (line_len > 0u) {
                line_len--;
                uart0_puts("\b \b");                /* erase the char on screen */
            }
        } else if (ch >= ' ' && ch <= '~') {        /* printable ASCII */
            if (line_len < CLI_LINE_MAX - 1u) {
                line[line_len++] = to_upper(ch);
                uart0_putc(ch);                     /* echo what was typed */
            }
            /* line full: extra characters are dropped (and not echoed) */
        }
    }
}
