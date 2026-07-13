#include "uart_rx.h"

#include <stdarg.h>
#include <stdio.h>

#include "ti_msp_dl_config.h"

#define UART_RX_BUFFER_SIZE 128u
#define UART_TX_BUFFER_SIZE 512u

static volatile uint8_t s_rx_buf[UART_RX_BUFFER_SIZE];
static volatile uint32_t s_rx_head = 0u;
static volatile uint32_t s_rx_tail = 0u;
static volatile uint8_t s_rx_initialized = 0u;
static volatile uint32_t s_rx_overflow = 0u;
static volatile uint32_t s_hw_overrun = 0u;
static volatile uint8_t s_tx_buf[UART_TX_BUFFER_SIZE];
static volatile uint32_t s_tx_head = 0u;
static volatile uint32_t s_tx_tail = 0u;
static volatile uint32_t s_tx_drop = 0u;
static volatile uint32_t s_tx_enqueued = 0u;
static volatile uint32_t s_tx_sent = 0u;
/* uart0_printf_async is owned by test_task; keep formatting off its stack. */
static char s_tx_format_buf[256];

static void uart0_kick_tx(void)
{
    while ((s_tx_tail != s_tx_head) && !DL_UART_isTXFIFOFull(UART0_INST)) {
        DL_UART_transmitData(UART0_INST, s_tx_buf[s_tx_tail]);
        s_tx_tail = (s_tx_tail + 1u) % UART_TX_BUFFER_SIZE;
        ++s_tx_sent;
    }
    if (s_tx_tail == s_tx_head) {
        DL_UART_disableInterrupt(UART0_INST, DL_UART_INTERRUPT_TX);
    } else {
        DL_UART_clearInterruptStatus(UART0_INST, DL_UART_INTERRUPT_TX);
        DL_UART_enableInterrupt(UART0_INST, DL_UART_INTERRUPT_TX);
    }
}

void uart_rx_init(void)
{
    if (s_rx_initialized != 0u) {
        return;
    }

    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_rx_overflow = 0u;
    s_hw_overrun = 0u;
    s_tx_head = 0u;
    s_tx_tail = 0u;
    s_tx_drop = 0u;
    s_tx_enqueued = 0u;
    s_tx_sent = 0u;
    DL_UART_Main_setRXFIFOThreshold(UART0_INST, DL_UART_RX_FIFO_LEVEL_1_4_FULL);
    DL_UART_enableInterrupt(UART0_INST,
                            DL_UART_INTERRUPT_RX |
                            DL_UART_INTERRUPT_RX_TIMEOUT_ERROR |
                            DL_UART_INTERRUPT_OVERRUN_ERROR);
    NVIC_EnableIRQ(UART0_INST_INT_IRQN);
    s_rx_initialized = 1u;
}

void uart_rx_irq_handler(void)
{
    DL_UART_IIDX pending;

    do {
        pending = DL_UART_getPendingInterrupt(UART0_INST);

        switch (pending) {
        case DL_UART_IIDX_RX:
        case DL_UART_IIDX_RX_TIMEOUT_ERROR:
            while (!DL_UART_isRXFIFOEmpty(UART0_INST)) {
                uint32_t next_head = (s_rx_head + 1u) % UART_RX_BUFFER_SIZE;
                uint8_t data = DL_UART_receiveData(UART0_INST);

                if (next_head != s_rx_tail) {
                    s_rx_buf[s_rx_head] = data;
                    s_rx_head = next_head;
                } else {
                    ++s_rx_overflow;
                }
            }
            break;
        case DL_UART_IIDX_OVERRUN_ERROR:
            ++s_hw_overrun;
            DL_UART_clearInterruptStatus(UART0_INST, DL_UART_INTERRUPT_OVERRUN_ERROR);
            while (!DL_UART_isRXFIFOEmpty(UART0_INST)) {
                (void)DL_UART_receiveData(UART0_INST);
            }
            break;
        case DL_UART_IIDX_TX:
            uart0_kick_tx();
            break;
        default:
            break;
        }
    } while (pending != DL_UART_IIDX_NO_INTERRUPT);
}

int uart_rx_get_char(char *ch)
{
    if ((ch == NULL) || (s_rx_head == s_rx_tail)) {
        return 0;
    }

    *ch = (char)s_rx_buf[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1u) % UART_RX_BUFFER_SIZE;
    return 1;
}

int uart0_printf_async(const char *fmt, ...)
{
    va_list args;
    int len;
    uint32_t free_count;
    uint32_t primask;

    va_start(args, fmt);
    len = vsnprintf(s_tx_format_buf, sizeof(s_tx_format_buf), fmt, args);
    va_end(args);
    if (len < 0) {
        return 0;
    }
    if ((uint32_t)len >= sizeof(s_tx_format_buf)) {
        len = (int)(sizeof(s_tx_format_buf) - 1u);
    }

    primask = __get_PRIMASK();
    __disable_irq();
    free_count = (s_tx_tail + UART_TX_BUFFER_SIZE - s_tx_head - 1u) %
                 UART_TX_BUFFER_SIZE;
    if ((uint32_t)len > free_count) {
        ++s_tx_drop;
        if (primask == 0u) {
            __enable_irq();
        }
        return 0;
    }
    for (int i = 0; i < len; ++i) {
        s_tx_buf[s_tx_head] = (uint8_t)s_tx_format_buf[i];
        s_tx_head = (s_tx_head + 1u) % UART_TX_BUFFER_SIZE;
    }
    s_tx_enqueued += (uint32_t)len;
    uart0_kick_tx();
    if (primask == 0u) {
        __enable_irq();
    }
    return len;
}

void uart_rx_get_stats(uart_rx_stats_t *stats)
{
    if (stats == NULL) {
        return;
    }

    stats->rx_overflow = s_rx_overflow;
    stats->hw_overrun = s_hw_overrun;
    stats->tx_drop = s_tx_drop;
    stats->tx_enqueued = s_tx_enqueued;
    stats->tx_sent = s_tx_sent;
    stats->tx_pending = (s_tx_head + UART_TX_BUFFER_SIZE - s_tx_tail) %
                        UART_TX_BUFFER_SIZE;
}

void uart_rx_clear_stats(void)
{
    s_rx_overflow = 0u;
    s_hw_overrun = 0u;
}
