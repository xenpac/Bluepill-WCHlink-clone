// this is using the hardware Cortex-M3 DWT (Data Watchpoint and Trace) Unit todo precise timing.
// i had problems with this and so stick with the old scool _nop() version ;)

#include "stm32f103_md.h"
#include <stdint.h>

/*
 CH32V00x uses WCH's proprietary debug module (DMI=DebugModuleInterface)

 This is the implementation of the Single-Wire Debug Interface (SWIO) used in WCH-RISCV chips


 Implementing printing from your CH32V00x target to your PC is possible without needing a separate UART connection.
 On your ch32v00x target-software printing is done by writing to the chips DATA0 Debug register.
 As such printf will send its output to the Debug-Interface instaed of to the serial port.

 DATA0-register is polled over the SWIO interface, and through the WCH-Link probe then over USB into the PC to a running
 minichlink -T terminal .
 As such the minichlink.exe -T opens the connection to your target and constantly polls the written bytes to display them.
 I guess writing back/receive is also possible.


 If you use the open-source ch32fun stack, SWIO printing is built directly into the core library and achieves speeds around ~36 KB/s.

#define FUNCONF_USE_DEBUGPRINTF 1
#define FUNCONF_USE_UARTPRINTF  0

On the PC side in your CMD window start "minichlink.exe -T" as your remote terminal.

 How nice is that ;)
 */

// PB11 = Open-Drain SWIO (connect 2.2k pull-up to 3.3V + wire to CH32V003/006 PD1)
// PB10 = Open-Drain NRST (optional, wire to CH32V003/006 PD7)
#define SWIO_PIN     11U
#define NRST_PIN     10U

#define SWIO_LOW()   (GPIOB.BSRR = (1U << (SWIO_PIN + 16U))) // Pull PB11 Low
#define SWIO_HIGH()  (GPIOB.BSRR = (1U << SWIO_PIN))         // Release PB11 High (Open-Drain)
#define SWIO_READ()  ((GPIOB.IDR & (1U << SWIO_PIN)) != 0U)

#define NRST_LOW()   (GPIOB.BSRR = (1U << (NRST_PIN + 16U)))
#define NRST_HIGH()  (GPIOB.BSRR = (1U << NRST_PIN))

// Cortex-M3 DWT Cycle Counter registers (72 MHz -> 1 cycle = 13.89 ns)
#define DEMCR        (*(volatile uint32_t *)0xE000EDFCU)
#define DWT_CTRL     (*(volatile uint32_t *)0xE0001000U)
#define DWT_CYCCNT   (*(volatile uint32_t *)0xE0001004U)

static inline void delay_ticks(uint32_t ticks)
{
    uint32_t start = DWT_CYCCNT;
    while ((DWT_CYCCNT - start) < ticks)
    {
        __NOP();
    }
}

void swio_init(void)
{
    // Enable Cortex-M3 DWT 72 MHz cycle counter for deterministic nanosecond timing
    DEMCR     |= (1U << 24); // TRCENA
    DWT_CYCCNT = 0;
    DWT_CTRL  |= 1U;         // CYCCNTENA

    // PB10 is at CRH bits [11:8], PB11 is at CRH bits [15:12]
    // Mode 0x7 = Open-Drain Output 50MHz (CNF=01, MODE=11)
    GPIOB.CRH = (GPIOB.CRH & ~((0xFU << 8) | (0xFU << 12))) | (0x7U << 8) | (0x7U << 12);
    SWIO_HIGH();
    NRST_HIGH();
}

// Send a single bit (1 = short low ~220ns, 0 = long low ~835ns)
static inline void swio_write_bit(uint8_t bit)
{
    if (bit)
    {
        SWIO_LOW();
        delay_ticks(16);  // ~220 ns low  (target expects 1t..2t = 125..250 ns)
        SWIO_HIGH();
        delay_ticks(20);  // ~250 ns high recovery for 2.2k pull-up
    }
    else
    {
        SWIO_LOW();
        delay_ticks(62);  // ~835 ns low  (target expects ~6t..8t = 750..1000 ns)
        SWIO_HIGH();
        delay_ticks(20);  // ~250 ns high recovery for 2.2k pull-up
    }
}

// Read a single bit driven by the CH32V00x target
static inline uint8_t swio_read_bit(void)
{
    SWIO_LOW();
    delay_ticks(15);      // ~165 ns host trigger pulse
    SWIO_HIGH();
    delay_ticks(24);      // Wait ~220 ns (2.2k pull-up rises if '1'; target holds '0' ~800 ns)
    uint8_t val = SWIO_READ() ? 1U : 0U;
    delay_ticks(40);      // Wait ~500 ns for target to release '0' and pull-up to settle high
    return val;
}


// Write a 32-bit word to a CH32V00x Debug Module register (7-bit addr)
void swio_write_reg(uint8_t addr, uint32_t data)
{
    __disable_irq();

    swio_write_bit(1); // Start bit
    for (int i = 6; i >= 0; i--)
    {
        swio_write_bit((addr >> i) & 1U);
    }
    swio_write_bit(1); // Write = 1

    for (int i = 31; i >= 0; i--)
    {
        swio_write_bit((data >> i) & 1U);
    }

    __enable_irq();
    delay_ticks(430); // ~1.5 us inter-packet gap @ 72 MHz
}

// Read a 32-bit word from a CH32V00x Debug Module register (7-bit addr)
uint32_t swio_read_reg(uint8_t addr)
{
    uint32_t data = 0;
    __disable_irq();

    swio_write_bit(1); // Start bit
    for (int i = 6; i >= 0; i--)
    {
        swio_write_bit((addr >> i) & 1U);
    }
    swio_write_bit(0); // Read = 0

    for (int i = 31; i >= 0; i--)
    {
        if (swio_read_bit())
        {
            data |= (1UL << i);
        }
    }

    __enable_irq();
    delay_ticks(430); // ~1.5 us inter-packet gap @ 72 MHz
    return data;
}

// Reset & unlock the CH32V00x 1-wire Debug Module
void swio_reset_target(void)
{
    NRST_LOW();
    SWIO_LOW();
    delay_ticks(144000); // Hold low 2.0 ms exact @ 72 MHz
    NRST_HIGH();
    delay_ticks(36000);  // Wait 500 us after NRST release
    SWIO_HIGH();
    delay_ticks(3600);   // Wait 50 us for pull-up settle

    // Required WCH unlock sequence to enable 1-wire debug responses
    swio_write_reg(0x7E, 0x5AA50400); // SHDWCFGR
    swio_write_reg(0x7D, 0x5AA50400); // CFGR
    swio_write_reg(0x10, 0x00000001); // DMCONTROL: dmactive = 1
}
