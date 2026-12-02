/* USART with interrupt driven receive and transmit rings. 115200 8N1 from the 16 MHz HSI.
 * HSI is trimmed to about 1 %, a UART tolerates a few percent: verify with the logic analyzer. */
#include "../pins.h"
#include "hal.h"

#define RING 256u   /* power of two */
static volatile uint8_t rx_buf[RING], tx_buf[RING];
static volatile uint32_t rx_head, rx_tail, tx_head, tx_tail, lost;

#define SR_PE   (1u << 0)
#define SR_FE   (1u << 1)
#define SR_NF   (1u << 2)
#define SR_ORE  (1u << 3)
#define SR_RXNE (1u << 5)
#define SR_TXE  (1u << 7)
#define CR1_RE      (1u << 2)
#define CR1_TE      (1u << 3)
#define CR1_RXNEIE  (1u << 5)
#define CR1_TXEIE   (1u << 7)
#define CR1_UE      (1u << 13)

void uart_init(void) {
    const uint32_t b = PIN_UART_BASE;
    RCC_APB1ENR |= PIN_UART_EN;
    (void)RCC_APB1ENR;
    hal_gpio_config(PIN_UART_TX_PORT, PIN_UART_TX_PIN, 2, 1, 0, PIN_UART_TX_AF);
    hal_gpio_config(PIN_UART_RX_PORT, PIN_UART_RX_PIN, 2, 1, 0, PIN_UART_RX_AF);
    USART_BRR(b) = (HAL_CPU_HZ + PIN_UART_BAUD / 2u) / PIN_UART_BAUD;   /* oversampling by 16: BRR = fck / baud = 139 */
    USART_CR1(b) = CR1_UE | CR1_TE | CR1_RE | CR1_RXNEIE;
    NVIC_ISER(PIN_UART_IRQN) = 1u << (PIN_UART_IRQN % 32u);
}

void PIN_UART_ISR(void) {
    const uint32_t b = PIN_UART_BASE;
    const uint32_t sr = USART_SR(b);
    if (sr & (SR_RXNE | SR_ORE)) {
        const uint32_t d = USART_DR(b);          /* reading SR then DR also clears ORE */
        const uint32_t next = (rx_head + 1u) % RING;
        if ((sr & (SR_ORE | SR_FE | SR_NF | SR_PE)) || next == rx_tail) {
            lost++;                              /* a byte with a line error is dropped, never parsed */
        } else {
            rx_buf[rx_head] = (uint8_t)d;
            rx_head = next;
        }
    }
    if ((sr & SR_TXE) && (USART_CR1(b) & CR1_TXEIE)) {
        if (tx_tail == tx_head) {
            USART_CR1(b) &= ~CR1_TXEIE;
        } else {
            USART_DR(b) = tx_buf[tx_tail];
            tx_tail = (tx_tail + 1u) % RING;
        }
    }
}

int uart_getc(void) {
    if (rx_tail == rx_head) return -1;
    const uint8_t c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1u) % RING;
    return c;
}

size_t uart_write(const uint8_t *p, size_t n) {
    const uint32_t used = (tx_head - tx_tail + RING) % RING;
    if (n == 0 || n > RING - 1u - used) return 0;
    uint32_t h = tx_head;
    for (size_t i = 0; i < n; i++) {
        tx_buf[h] = p[i];
        h = (h + 1u) % RING;
    }
    tx_head = h;
    USART_CR1(PIN_UART_BASE) |= CR1_TXEIE;
    return n;
}

uint32_t uart_rx_lost(void) { return lost; }
