/*
 * WCH-Link Composite USB Probe Clone (ID 1a86:8010) on STM32F103C6 Bluepill Board
 *
 * USB-Interfaces:
 *   - Interface 0: Control Interface USB Management. (EP0 OUT = 0x00, EP0 IN = 0x80)
 *   - Interface 1: minichlink command interface (EP1 OUT = 0x01, EP1 IN = 0x81)
 *   - Interface 2: currently not used. (EP2 OUT = 0x02, EP2 IN = 0x82). (planed for bulk data pipe for raw flash/memory transfers)
 *   - Interfaces 3/4: CDC-ACM Virtual COM Port (EP3 OUT = 0x03, EP3 IN = 0x83, EP4 IN = 0x84)
 *
 * STM32F103C6/8 (LQFP48) Pin Assignments:
 *   PA9   USART1_TX    out   AF_PP 50MHz    Connect to Target RX. general purpose hardware uart 115200/8N1
 *   PA10  USART1_RX    in    IN_PU          Connect to Target TX. also for flashing Blupill with initial software.
 *   PA11  USB D-       automatic
 *   PA12  USB D+       automatic (with 1.5k pull-up to 3.3V)
 *   PA13  SWDIO        in/out               ST-Link/cmsis-dap probe programmer interface
 *   PA14  SWCLK        in/out               same
 *   PC13  LED0         out   OUT_OD 2MHz    On-board LED (1Hz idle heartbeat, solid/flicker when busy)
 *   PB1  = Push-Pull SWCLK        (connect to PA14 on 2-wire CH32V20x/V30x; leave unconnected for 1-wire) for 2-Wire SDI target
 *   PB11 = Open-Drain SWIO/SWDIO  (connect 2.2k pull-up to 3.3V + wire to Target SWIO/SWDIO)
 *   PB10 = Open-Drain NRST        (optional, wire to Target NRST)
 */

// C - Thomas Krueger, Hofgeismar Germany, December 2026

#include <stddef.h>
#include <stdint.h>

#include "stm32f103_md.h"
#include "clock.h"
#include "gpio2.h"
#include "printf.h"
#include "usb.h"
#include "stm32f103usb.h"
#include "swio.h"

// Array of pins to be configured
static struct gpio_config_t
{
    enum GPIO_Pin  pins;
    enum GPIO_Conf mode;
} pin_cfgs[] =
{
    {LED0_PIN, Mode_Out_OD_2MHz},   // PC13 status LED
    {PA9,      Mode_AF_PP_50MHz},   // USART1 TX -> Target RX
    {PA10,     Mode_IPU},         // USART1 RX <- Target TX
    {0, 0},                         // eot
};

// Setup IRQ priorities
enum { IRQ_PRIORITY_GROUPING = 5 };
struct
{
    enum IRQn_Type irq;
    uint8_t        group, sub;
} irqprios[] =
{
    {SysTick_IRQn,          0, 0},
    {USART1_IRQn,           1, 0},  // High priority so 115200 baud RX never overruns during SWIO
    {USB_LP_CAN1_RX0_IRQn,  2, 0},
    {TIM3_IRQn,             3, 0},
    {None_IRQn, 0xff, 0xff},
};

// ============================================================================
// Status / Busy LED Indicator (PC13)
// ============================================================================
static volatile uint8_t led_busy_ticks = 0;

static inline void led_trigger_busy(void)
{
    led0_on();          // Active-low on Bluepill PC13 -> turns LED ON immediately
    led_busy_ticks = 3; // Hold lit for ~100-150 ms (at 20 Hz TIM3 rate)
}

// 20 Hz (50 ms) timer: holds LED solid during SWIO/UART activity, otherwise 1 Hz heartbeat
void TIM3_IRQ_Handler(void)
{
    if ((TIM3.SR & TIM_SR_UIF) == 0)
        return;

    TIM3.SR &= ~TIM_SR_UIF;

    if (led_busy_ticks > 0)
    {
        led_busy_ticks--;
        led0_on();
        return;
    }

    // Idle 1 Hz heartbeat (toggle every 10 ticks = 500 ms)
    static uint8_t idle_div = 0;
    if (++idle_div >= 10)
    {
        idle_div = 0;
        led0_toggle();
    }
}

// ==========================================================================================================
// Lock-Free Single-Producer / Single-Consumer Ring Buffers for UART <-> USB CDC/Communications Device Class
// ==========================================================================================================
#define UART_RX_RING_SZ 256  // Target -> PC (must be power of 2)
#define UART_TX_RING_SZ 512  // PC -> Target (must be power of 2)

static volatile uint8_t  uart_rx_ring[UART_RX_RING_SZ];
static volatile uint16_t uart_rx_head = 0;
static volatile uint16_t uart_rx_tail = 0;

static volatile uint8_t  uart_tx_ring[UART_TX_RING_SZ];
static volatile uint16_t uart_tx_head = 0;
static volatile uint16_t uart_tx_tail = 0;

static inline uint16_t uart_tx_free(void)
{
    uint16_t head = uart_tx_head;
    uint16_t tail = uart_tx_tail;
    return (UART_TX_RING_SZ - 1U) - ((head - tail) & (UART_TX_RING_SZ - 1U));
}

static void usart1_init(uint32_t baud)
{
    if (baud == 0)
        baud = 115200;

    RCC.APB2ENR |= RCC_APB2ENR_USART1EN;

    USART1.CR1 = 0;
    USART1.CR2 = 0;
    USART1.CR3 = 0;
    // APB2 clock = 72 MHz -> BRR = 72,000,000 / baud
    USART1.BRR = (uint16_t)((72000000U + (baud / 2U)) / baud);
    USART1.CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    NVIC_EnableIRQ(USART1_IRQn);
}

// Queue bytes from USB EP3 OUT into USART1 TX ring buffer with NAK flow control
static void usart1_queue_tx(const uint8_t *data, size_t len)
{
    led_trigger_busy();

    for (size_t i = 0; i < len; ++i)
    {
        uint16_t next = (uart_tx_head + 1U) & (UART_TX_RING_SZ - 1U);
        if (next == uart_tx_tail)
            break; // Buffer full
        uart_tx_ring[uart_tx_head] = data[i];
        uart_tx_head = next;
    }

    // Enable TX Empty interrupt to start shifting bytes out PA9
    USART1.CR1 |= USART_CR1_TXEIE;

    // Hold EP3 OUT in NAK if less than one full 32B USB packet of free space remains
    if (uart_tx_free() < 32)
    {
        usb_ep_set_stat_rx(3, USB_EP_STAT_NAK);
    }
}

// USART1 Interrupt: moves bytes between hardware DR and RAM ring buffers
void USART1_IRQ_Handler(void)
{
    uint32_t sr = USART1.SR;

    // 1. Byte received from Target on PA10
    if (sr & (USART_SR_RXNE | USART_SR_ORE))
    {
        uint8_t ch = (uint8_t)(USART1.DR & 0xFFU);
        uint16_t next = (uart_rx_head + 1U) & (UART_RX_RING_SZ - 1U);
        if (next != uart_rx_tail)
        {
            uart_rx_ring[uart_rx_head] = ch;
            uart_rx_head = next;
        }
    }

    // 2. Ready to transmit next byte to Target on PA9
    if ((sr & USART_SR_TXE) && (USART1.CR1 & USART_CR1_TXEIE))
    {
        if (uart_tx_tail != uart_tx_head)
        {
            USART1.DR = uart_tx_ring[uart_tx_tail];
            uart_tx_tail = (uart_tx_tail + 1U) & (UART_TX_RING_SZ - 1U);

            // Re-arm EP3 OUT once >= 32 bytes of buffer space are free again
            if (uart_tx_free() >= 32)
            {
                NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
                if (usb_ep_get_stat_rx(3) == USB_EP_STAT_NAK)
                {
                    usb_ep_set_stat_rx(3, USB_EP_STAT_VALID);
                }
                NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
            }
        }
        else
        {
            // Nothing left to send -> disable TXE interrupt
            USART1.CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

// Flush buffered Target UART RX bytes up to PC over CDC EP3 IN (0x83)
static void cdc_service_uart_rx(void)
{
    uint16_t head = uart_rx_head;
    uint16_t tail = uart_rx_tail;
    if (head == tail)
        return;

    led_trigger_busy();

    uint8_t pkt[64];
    size_t  n = 0;

    while (tail != head && n < sizeof(pkt))
    {
        pkt[n++] = uart_rx_ring[tail];
        tail = (tail + 1U) & (UART_RX_RING_SZ - 1U);
    }

    // Temporarily mask USB IRQ so EP3 IN and EP1 SWIO never collide on USB.EPR
    NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
    size_t sent = usb_send_ep(3, pkt, n);
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);

    if (sent > 0)
    {
        uart_rx_tail = (uart_rx_tail + (uint16_t)sent) & (UART_RX_RING_SZ - 1U);
    }
}

// ============================================================================
// Big-Endian Helpers for WCH-Link Protocol
// ============================================================================
static inline uint32_t get_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  |
           ((uint32_t)p[3]);
}

static inline void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v);
}



// ============================================================================
// WCH-Link EP1 Command Handler (0x01 OUT -> 0x81 IN)
// ============================================================================
static void exec_dmi_cmd_08(const uint8_t *cmd_pkt, uint8_t *rsp_pkt)
{
    uint8_t  dmi_addr = cmd_pkt[3] & 0x7F;
    uint32_t data     = get_be32(&cmd_pkt[4]);
    uint8_t  op       = cmd_pkt[8]; // 1 = Read, 2 = Write, 0 = NOP

    if (op == 2)
    {
        swio_write_reg(dmi_addr, data);
    }
    else if (op == 1)
    {
        data = swio_read_reg(dmi_addr);
    }

    rsp_pkt[0] = 0x82;
    rsp_pkt[1] = 0x08;
    rsp_pkt[2] = 0x06;
    rsp_pkt[3] = dmi_addr;
    put_be32(&rsp_pkt[4], data);
    rsp_pkt[8] = 0x00; // Status: 0 = Success
}



void wchlink_handle_packet(const uint8_t *rx, size_t len)
{
    if (len < 3 || rx[0] != 0x81)
        return;

    led_trigger_busy();

    uint8_t cmd = rx[1];
    uint8_t reply[64];
    size_t  rlen = 0;

    if (cmd == 0x08)
    {
        // Fast path: process ALL packed 9-byte DMI commands in this USB packet
        size_t offset = 0;
        while ((offset + 9) <= len && (rlen + 9) <= sizeof(reply))
        {
            if (rx[offset] != 0x81 || rx[offset + 1] != 0x08)
                break;

            exec_dmi_cmd_08(&rx[offset], &reply[rlen]);
            offset += 9;
            rlen   += 9;
        }
    }
    else
    {
        switch (cmd)
        {
        case 0x0D: // Probe Info / Attach / Detach
        {
            uint8_t sub = (len >= 4) ? rx[3] : 0;
            if (sub == 0x01)
            {
                // Report WCH-LinkE v2.19 (0x02, 0x13)
                reply[0] = 0x82;
                reply[1] = 0x0D;
                reply[2] = 0x04;
                reply[3] = 0x02; // Major = 2
                reply[4] = 0x13; // Minor = 19 (0x13)
                reply[5] = 0x12; // WCH-LinkE identifier
                reply[6] = 0x00;
                rlen = 7;
            }
            else if (sub == 0x02)
            {
                // Attach to target (auto-detects 1-wire SWIO or 2-wire SDI) and read CHIPID
                swio_reset_target();
                uint32_t chip_id = swio_read_reg(0x7F);

                if (chip_id == 0x00000000 || chip_id == 0xFFFFFFFF)
                {
                    chip_id = swio_is_2wire() ? 0x20310500 : 0x00300500;
                }
// Map upper bits of CHIPID to WCH-Link family code
                uint8_t  family = 0x05; // Default: CH32V003
                uint32_t prefix = chip_id & 0xFFF00000U;
                if (prefix == 0x00200000U || prefix == 0x00400000U ||
                        prefix == 0x00500000U || prefix == 0x00600000U ||
                        prefix == 0x00700000U)
                {
                    family = 0x0E; // CH32V002 / V004 / V005 / V006 / V007 (1-wire)
                }
                else if (prefix == 0x03500000U || prefix == 0x03300000U)
                {
                    family = 0x06; // CH32X033 / CH32X035 (1-wire)
                }
                else if (prefix == 0x10300000U)
                {
                    family = 0x0C; // CH32L103 (1-wire)
                }
                else if (prefix == 0x20300000U || prefix == 0x20800000U)
                {
                    family = 0x02; // CH32V203 / CH32V208 (2-wire)
                }
                else if (prefix == 0x30300000U || prefix == 0x30500000U || prefix == 0x30700000U)
                {
                    family = 0x03; // CH32V303 / CH32V305 / CH32V307 (2-wire)
                }
                else if (swio_is_2wire())
                {
                    family = 0x02; // Generic 2-wire RISC-V fallback
                }
                reply[0] = 0x82;
                reply[1] = 0x0D;
                reply[2] = 0x05;
                reply[3] = family;
                put_be32(&reply[4], chip_id);
                rlen = 8;
            }
            else
            {
// Detach / Unknown subcommand ACK
                reply[0] = 0x82;
                reply[1] = 0x0D;
                reply[2] = 0x01;
                reply[3] = sub;
                rlen = 4;
            }
            break;
        }
        case 0x0B: // Target Reset Control
        {
            uint8_t mode = (len >= 4) ? rx[3] : 0;
            if (mode == 0x01 || mode == 0x03)
            {
                swio_reset_target();
            }
            reply[0] = 0x82;
            reply[1] = 0x0B;
            reply[2] = 0x01;
            reply[3] = 0x01;
            rlen = 4;
            break;
        }
        case 0x0C: // Set SWIO Speed
        default:
        {
            reply[0] = 0x82;
            reply[1] = cmd;
            reply[2] = 0x01;
            reply[3] = 0x01;
            rlen = 4;
            break;
        }
        }
    }
    if (rlen > 0)
    {
        while (usb_send_ep(1, reply, rlen) == 0)
        {
            if (usb_state() != USB_CONFIGURED)
                break;
        }
    }
}



// Pure Interrupt Service Routine for USB Events & Data
void USB_LP_CAN1_RX0_IRQ_Handler(void)
{
    uint8_t ep = 0;
    uint8_t buf[64];
    size_t  len = usb_recv_ep(&ep, buf, sizeof(buf));
    if (len > 0)
    {
        if (ep == 1)
        {
// WCH-Link debugger command arrived on EP1 OUT (0x01) from PC
            wchlink_handle_packet(buf, len);
        }
        else if (ep == 3)
        {
// Forward incoming CDC Virtual COM Port bytes to USART1 TX (PA9)
            usart1_queue_tx(buf, len); // output on hardware uart
        }
    }
}



int main(void)
{
    uint8_t rf = (RCC.CSR >> 24) & 0xfc; // read reset reason register, if we want to know why reset occured.
    (void)rf; // avoid compiler unused variable warning
    RCC.CSR |= RCC_CSR_RMVF; // reset the reason register
    SysTick_Config(1U << 24); // set to 72Mhz clock
    NVIC_SetPriorityGrouping(IRQ_PRIORITY_GROUPING);
    for (int i = 0; irqprios[i].irq != None_IRQn; i++) // set the interrupt priorities for every peripheral interrupt
    {
        NVIC_SetPriority(irqprios[i].irq, NVIC_EncodePriority(IRQ_PRIORITY_GROUPING, irqprios[i].group, irqprios[i].sub));
    }
    RCC.APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;
    RCC.APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_USBEN; // enable peripheral clocks
    delay(10);
    for (const struct gpio_config_t* p = pin_cfgs; p->pins; ++p) // configure io pins
    {
        gpioConfig(p->pins, p->mode);
    }
    swio_init();
    usart1_init(115200);
    led0_off();
// Enable 20 Hz (50 ms) TIM3 for LED busy hold + 1 Hz idle heartbeat
    TIM3.DIER |= TIM_DIER_UIE;
    TIM3.PSC = 7200 - 1;
    TIM3.ARR = 500 - 1;
    TIM3.CR1 |= TIM_CR1_CEN;
    NVIC_EnableIRQ(TIM3_IRQn);
// Force USB re-enumeration by pulling PA12 (USB D+) low briefly
    gpioConfig(PA12, Mode_Out_OD_2MHz);
    digitalLo(PA12);
    delay(1000 * 1000);
    gpioConfig(PA12, Mode_IN);
    usb_init();
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
    while (1)
    {
        cdc_service_uart_rx(); // send uart rx data over usb to pc, if any in the fifo.
        __WFI(); // WaitForInterrupt: sleep if no interrupt occurs. we are woken by any interrupt and do one loop.
    }
    return 0;
}