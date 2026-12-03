/* uart0.c - polled UART0 driver for the debug CLI.
 *
 * Register descriptions: KL46 RM chapter "Universal Asynchronous
 * Receiver/Transmitter (UART0)" (UART0 is a different block from UART1/2,
 * which have their own chapter), plus the SIM and PORT chapters.
 * PTA1/PTA2 = UART0_RX/TX on ALT2: KL46 RM chapter "Signal Multiplexing and
 * Signal Descriptions", pinout table, and the FRDM-KL46Z schematic (OpenSDA).
 */
#include "uart0.h"
#include "config.h"
#include "MKL46Z4.h"

#define UART0_OSR 16u   /* oversampling: each bit sampled 16 times */

void uart0_init(uint32_t baud)
{
    /* SIM_SCGC4: UART0=1 clock gate on. SIM_SCGC5: PORTA=1 so we can set the pin mux. */
    SIM->SCGC4 |= SIM_SCGC4_UART0_MASK;
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;

    /* SIM_SOPT2: UART0SRC=1 clocks UART0 from "MCGFLLCLK or MCGPLLCLK/2";
     * clock_init() set PLLFLLSEL=1, so that is MCGPLLCLK/2 = 48 MHz. */
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_UART0SRC_MASK) | SIM_SOPT2_UART0SRC(1);

    /* PORTA_PCR1/2: MUX=2 (ALT2) connects PTA1 to UART0_RX and PTA2 to UART0_TX. */
    PORTA->PCR[1] = PORT_PCR_MUX(2);
    PORTA->PCR[2] = PORT_PCR_MUX(2);

    /* UART0_C2: TE=0, RE=0. Transmitter and receiver must be off while we change the baud rate. */
    UART0->C2 = 0u;

    /* UART0_C1: all 0 = 8 data bits, no parity. UART0_C3: no error interrupts, normal TX polarity. */
    UART0->C1 = 0u;
    UART0->C3 = 0u;

    /* UART0_C4: OSR field = oversampling ratio - 1 (15 -> 16x). */
    UART0->C4 = UART0_C4_OSR(UART0_OSR - 1u);

    /* Baud = UART0 clock / (OSR * SBR). Round to nearest:
     * 48 MHz / (16 * 115200) = 26.04 -> SBR 26 -> 115385 baud (+0.16%). */
    uint32_t sbr = (UART0_CLOCK_HZ + (UART0_OSR * baud) / 2u) / (UART0_OSR * baud);

    /* UART0_BDH: SBR[12:8] (SBNS=0 one stop bit, edge interrupts off).
     * UART0_BDL: SBR[7:0]. The new rate takes effect when BDL is written, so BDH goes first. */
    UART0->BDH = UART0_BDH_SBR(sbr >> 8);
    UART0->BDL = UART0_BDL_SBR(sbr & 0xFFu);

    /* UART0_S1: OR, NF, FE, PF are write-1-to-clear on UART0. Clear leftovers. */
    UART0->S1 = UART0_S1_OR_MASK | UART0_S1_NF_MASK | UART0_S1_FE_MASK | UART0_S1_PF_MASK;

    /* UART0_C2: TE=1, RE=1 enable transmitter and receiver (no interrupts yet). */
    UART0->C2 = UART0_C2_TE_MASK | UART0_C2_RE_MASK;
}

void uart0_putc(char c)
{
    /* UART0_S1 TDRE=1: transmit data register empty, safe to write the next byte. */
    while ((UART0->S1 & UART0_S1_TDRE_MASK) == 0u) {
    }
    UART0->D = (uint8_t)c;   /* UART0_D: writing queues the byte for transmit */
}

void uart0_puts(const char *s)
{
    while (*s != '\0') {
        uart0_putc(*s++);
    }
}

void uart0_put_u32(uint32_t value)
{
    char digits[10];   /* 4294967295 has 10 digits */
    int n = 0;
    do {
        digits[n++] = (char)('0' + (value % 10u));
        value /= 10u;
    } while (value != 0u);
    while (n > 0) {
        uart0_putc(digits[--n]);
    }
}

int uart0_getc(void)
{
    uint8_t status = UART0->S1;

    /* UART0_S1 OR=1 (overrun): a byte arrived before we read the previous one.
     * On UART0 the receiver stores nothing new while OR is set, so clear it
     * (write 1) or RX stops for good. The lost byte is gone either way. */
    if (status & UART0_S1_OR_MASK) {
        UART0->S1 = UART0_S1_OR_MASK;
    }

    /* UART0_S1 RDRF=1: a received byte is waiting in UART0_D. Reading D clears RDRF. */
    if (status & UART0_S1_RDRF_MASK) {
        return (int)UART0->D;
    }
    return -1;
}
