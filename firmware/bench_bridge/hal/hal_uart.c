/* USART with interrupt driven receive and transmit rings. 115200 8N1 from the 16 MHz HSI.
 * HSI accuracy, data sheet DS8626 table 34: +-1 % at 25 degC (factory calibrated, part not soldered), -4 to +4 % over -10 to 85 degC,
 * -8 to +4.5 % over -40 to 105 degC. BRR = 139 itself is 0.08 % low. A 10 bit frame tolerates about +-5 % in total (my estimate): at
 * room temperature this is fine, at the extremes of the temperature range the link may fail. Check the bit time with the logic analyzer. */
#include "../pins.h"
#include "hal.h"

#define RING 256u   /* power of two */
static volatile uint8_t rx_buf[RING], tx_buf[RING];
static volatile uint32_t rx_head, rx_tail, tx_head, tx_tail, lost;


void uart_init(void) {
    const uint32_t b = PIN_UART_BASE;
    RCC_APB1ENR |= PIN_UART_EN;
    (void)RCC_APB1ENR;
    hal_gpio_config(PIN_UART_TX_PORT, PIN_UART_TX_PIN, GPIO_MODE_AF, GPIO_PULL_UP, GPIO_OTYPE_PP, PIN_UART_TX_AF);
    hal_gpio_config(PIN_UART_RX_PORT, PIN_UART_RX_PIN, GPIO_MODE_AF, GPIO_PULL_UP, GPIO_OTYPE_PP, PIN_UART_RX_AF);
    USART_BRR(b) = (HAL_CPU_HZ + PIN_UART_BAUD / 2u) / PIN_UART_BAUD;   /* oversampling by 16: BRR = fck / baud = 139 */
    USART_CR1(b) = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_ISER(PIN_UART_IRQN) = 1u << (PIN_UART_IRQN % 32u);
}

void PIN_UART_ISR(void) {
    const uint32_t b = PIN_UART_BASE;
    const uint32_t sr = USART_SR(b);
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        const uint32_t d = USART_DR(b);          /* reading SR then DR also clears ORE */
        const uint32_t next = (rx_head + 1u) % RING;
        if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NF | USART_SR_PE)) || next == rx_tail) {
            lost++;                              /* a byte with a line error is dropped, never parsed */
        } else {
            rx_buf[rx_head] = (uint8_t)d;
            rx_head = next;
        }
    }
    if ((sr & USART_SR_TXE) && (USART_CR1(b) & USART_CR1_TXEIE)) {
        if (tx_tail == tx_head) {
            USART_CR1(b) &= ~USART_CR1_TXEIE;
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
    USART_CR1(PIN_UART_BASE) |= USART_CR1_TXEIE;
    return n;
}

uint32_t uart_rx_lost(void) { return lost; }
