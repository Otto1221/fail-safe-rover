/* uart0.c - interrupt-driven UART0 with RX and TX ring buffers.
 *
 * Register descriptions: KL46 RM chapter "Universal Asynchronous
 * Receiver/Transmitter (UART0)" (UART0 is a different block from UART1/2,
 * which have their own chapter), plus the SIM and PORT chapters.
 * PTA1/PTA2 = UART0_RX/TX on ALT2: KL46 RM chapter "Signal Multiplexing and
 * Signal Descriptions", pinout table, and the FRDM-KL46Z schematic (OpenSDA).
 * NVIC: ARM "Cortex-M0+ Devices Generic User Guide", section 4.2.
 *
 * Concurrency (PLAN.md): the ISR uses the rings directly; every task-side
 * access is inside __disable_irq() so the ISR can't run halfway through it.
 * No locks in the ISR.
 */
#include "uart0.h"
#include "config.h"
#include "ring_buffer.h"
#include "MKL46Z4.h"

#define UART0_OSR     16u    /* oversampling: each bit sampled 16 times */
#define RX_RING_SIZE  256u   /* power of two; 22 ms of input at 115200 baud */
#define TX_RING_SIZE  512u   /* power of two */

/* UART0_S1 error flags. On UART0 these are write-1-to-clear. */
#define S1_ERROR_MASK (UART0_S1_OR_MASK | UART0_S1_NF_MASK | UART0_S1_FE_MASK | UART0_S1_PF_MASK)

static uint8_t rx_storage[RX_RING_SIZE];
static uint8_t tx_storage[TX_RING_SIZE];
static ring_buffer_t rx_ring;
static ring_buffer_t tx_ring;

static volatile uint32_t rx_overflow;
static volatile uint32_t hw_errors;
static volatile uint32_t tx_dropped;

void uart0_init(uint32_t baud)
{
    rb_init(&rx_ring, rx_storage, RX_RING_SIZE);
    rb_init(&tx_ring, tx_storage, TX_RING_SIZE);

    /* SIM_SCGC4: UART0=1 clock gate on. SIM_SCGC5: PORTA=1 so we can set the pin mux. */
    SIM->SCGC4 |= SIM_SCGC4_UART0_MASK;
    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK;

    /* SIM_SOPT2: UART0SRC=1 clocks UART0 from "MCGFLLCLK or MCGPLLCLK/2";
     * clock_init() set PLLFLLSEL=1, so that is MCGPLLCLK/2 = 48 MHz. */
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_UART0SRC_MASK) | SIM_SOPT2_UART0SRC(1);

    /* PORTA_PCR1/2: MUX=2 (ALT2) connects PTA1 to UART0_RX and PTA2 to UART0_TX. */
    PORTA->PCR[1] = PORT_PCR_MUX(2);
    PORTA->PCR[2] = PORT_PCR_MUX(2);

    /* UART0_C2: TE=0, RE=0, all interrupts off. Must be off while we change the baud rate. */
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
    UART0->S1 = S1_ERROR_MASK;

    /* UART0_C2: TE=1 transmitter on, RE=1 receiver on, RIE=1 interrupt when a
     * byte arrives (RDRF). TIE (transmit-empty interrupt) is turned on only
     * while the TX ring has bytes, by uart0_write(). */
    UART0->C2 = UART0_C2_TE_MASK | UART0_C2_RE_MASK | UART0_C2_RIE_MASK;

    /* NVIC_ISER: let the UART0 interrupt (IRQ 12) reach the CPU. */
    NVIC_EnableIRQ(UART0_IRQn);
}

/* Replaces the weak default in startup/startup_mkl46z4.c (vector "UART0_IRQHandler"). */
void UART0_IRQHandler(void)
{
    uint8_t s1 = UART0->S1;                      /* UART0_S1: read status first */
    uint8_t errors = s1 & S1_ERROR_MASK;

    /* UART0_S1 RDRF=1: a byte is waiting in UART0_D; reading D clears RDRF. */
    if (s1 & UART0_S1_RDRF_MASK) {
        uint8_t byte = UART0->D;
        if (errors & (UART0_S1_NF_MASK | UART0_S1_FE_MASK | UART0_S1_PF_MASK)) {
            /* Noise, framing or parity error on this byte: it is garbage
             * (e.g. a break while the USB cable is unplugged). Drop it. */
        } else if (!rb_put(&rx_ring, byte)) {
            rx_overflow++;
        }
    }

    /* OR=1 (overrun): a byte arrived before the previous one was read. On UART0
     * the receiver stores nothing new while OR is set, so clear it (write 1)
     * or RX stops for good. Same write clears NF/FE/PF. */
    if (errors != 0u) {
        UART0->S1 = errors;
        hw_errors++;
    }

    /* UART0_C2 TIE=1 and UART0_S1 TDRE=1: transmitter can take the next byte. */
    if ((UART0->C2 & UART0_C2_TIE_MASK) && (s1 & UART0_S1_TDRE_MASK)) {
        uint8_t byte;
        if (rb_get(&tx_ring, &byte)) {
            UART0->D = byte;                     /* UART0_D: writing queues the byte for transmit */
        } else {
            UART0->C2 &= (uint8_t)~UART0_C2_TIE_MASK;   /* ring empty: stop TDRE interrupts */
        }
    }
}

bool uart0_read_byte(uint8_t *byte)
{
    uint32_t primask = __get_PRIMASK();   /* restore, not blindly enable, in case IRQs were already off */
    __disable_irq();
    bool got = rb_get(&rx_ring, byte);
    __set_PRIMASK(primask);
    return got;
}

bool uart0_write(const uint8_t *data, uint16_t len)
{
    bool queued = false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (rb_free(&tx_ring) >= len) {
        for (uint16_t i = 0; i < len; i++) {
            (void)rb_put(&tx_ring, data[i]);
        }
        /* UART0_C2 TIE=1: interrupt whenever TDRE=1, so the ISR drains the ring. */
        UART0->C2 |= UART0_C2_TIE_MASK;
        queued = true;
    } else {
        tx_dropped++;
    }
    __set_PRIMASK(primask);
    return queued;
}

void uart0_get_stats(uart0_stats_t *out)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    out->rx_overflow = rx_overflow;
    out->hw_errors = hw_errors;
    out->tx_dropped = tx_dropped;
    __set_PRIMASK(primask);
}
