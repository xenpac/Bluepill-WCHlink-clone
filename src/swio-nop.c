#include "stm32f103_md.h"
#include "swio.h"
#include <stdint.h>

/*
 * Dual 1-Wire SWIO & 2-Wire SDI Driver for WCH RISC-V Chips
 *
 * Pinout on STM32F103C6/C8 (Bluepill):
 *   PB1  = Push-Pull SWCLK        (connect to PA14 on CH32V20x/V30x; leave unconnected for 1-wire targets)
 *   PB11 = Open-Drain SWIO/SWDIO  (connect 2.2k pull-up to 3.3V + wire to Target SWIO/SWDIO)
 *   PB10 = Open-Drain NRST        (optional hardware reset line)
 */
#define SWCLK_PIN    1U
#define SWIO_PIN     11U
#define NRST_PIN     10U

#define SWCLK_LOW()  (GPIOB.BSRR = (1U << (SWCLK_PIN + 16U)))
#define SWCLK_HIGH() (GPIOB.BSRR = (1U << SWCLK_PIN))

#define SWIO_LOW()   (GPIOB.BSRR = (1U << (SWIO_PIN + 16U)))
#define SWIO_HIGH()  (GPIOB.BSRR = (1U << SWIO_PIN))
#define SWIO_READ()  ((GPIOB.IDR & (1U << SWIO_PIN)) != 0U)

#define NRST_LOW()   (GPIOB.BSRR = (1U << (NRST_PIN + 16U)))
#define NRST_HIGH()  (GPIOB.BSRR = (1U << NRST_PIN))

static uint8_t sdi_2wire_mode = 0;

uint8_t swio_is_2wire(void)
{
    return sdi_2wire_mode;
}

static inline void delay_cycles(uint32_t cycles)
{
    while (cycles--)
    {
        __NOP();
    }
}

void swio_init(void)
{
    // PB1  (CRL[7:4])   = 0x3 (Push-Pull Output 50MHz)
    // PB10 (CRH[11:8])  = 0x7 (Open-Drain Output 50MHz)
    // PB11 (CRH[15:12]) = 0x7 (Open-Drain Output 50MHz)
    GPIOB.CRL = (GPIOB.CRL & ~(0xFU << 4)) | (0x3U << 4);
    GPIOB.CRH = (GPIOB.CRH & ~((0xFU << 8) | (0xFU << 12))) | (0x7U << 8) | (0x7U << 12);

    SWCLK_HIGH();
    SWIO_HIGH();
    NRST_HIGH();
    sdi_2wire_mode = 0;
}

// ----------------------------------------------------------------------------
// Bit-level primitives (automatically selects 1-wire SWIO or 2-wire SDI)
// ----------------------------------------------------------------------------
static inline void swio_write_bit(uint8_t bit)
{
    if (sdi_2wire_mode)
    {
        SWCLK_LOW();
        if (bit)
            SWIO_HIGH();
        else
            SWIO_LOW();
        delay_cycles(4);  // Setup time before rising clock edge
        SWCLK_HIGH();
        delay_cycles(4);  // Hold time after rising clock edge
    }
    else
    {
        if (bit)
        {
            SWIO_LOW();
            delay_cycles(3);
            SWIO_HIGH();
            delay_cycles(4);
        }
        else
        {
            SWIO_LOW();
            delay_cycles(16);
            SWIO_HIGH();
            delay_cycles(4);
        }
    }
}

static inline uint8_t swio_read_bit(void)
{
    if (sdi_2wire_mode)
    {
        SWIO_HIGH();      // Release open-drain SWDIO so target can drive it
        SWCLK_LOW();
        delay_cycles(5);  // Allow target output + 2.2k pull-up to settle
        uint8_t val = SWIO_READ() ? 1U : 0U;
        SWCLK_HIGH();
        delay_cycles(4);
        return val;
    }
    else
    {
        SWIO_LOW();
        delay_cycles(3);
        SWIO_HIGH();
        delay_cycles(4);
        uint8_t val = SWIO_READ() ? 1U : 0U;
        delay_cycles(13);
        return val;
    }
}

// ----------------------------------------------------------------------------
// 41-bit DMI Register Read / Write
// ----------------------------------------------------------------------------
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

    if (sdi_2wire_mode)
    {
        // Extra clock cycle to latch the 41-bit frame in 2-wire SDI mode
        SWIO_HIGH();
        SWCLK_LOW();
        delay_cycles(4);
        SWCLK_HIGH();
    }

    __enable_irq();
    delay_cycles(sdi_2wire_mode ? 40 : 150);
}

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

    if (sdi_2wire_mode)
    {
        SWIO_HIGH();
        SWCLK_LOW();
        delay_cycles(4);
        SWCLK_HIGH();
    }

    __enable_irq();
    delay_cycles(sdi_2wire_mode ? 40 : 150);
    return data;
}

// ----------------------------------------------------------------------------
// Auto-detecting Target Reset & Debug Activation (1-wire first, 2-wire fallback)
// ----------------------------------------------------------------------------
void swio_reset_target(void)
{
    // 1. Try 1-wire SWIO attach first (CH32V003 / V006 / X035 / L103)
    sdi_2wire_mode = 0;
    SWCLK_HIGH();
    NRST_LOW();
    SWIO_LOW();
    delay_cycles(144000);
    NRST_HIGH();
    delay_cycles(36000);
    SWIO_HIGH();
    delay_cycles(1000);

    swio_write_reg(0x7E, 0x5AA50400); // SHDWCFGR
    swio_write_reg(0x7D, 0x5AA50400); // CFGR
    swio_write_reg(0x10, 0x00000001); // DMCONTROL: dmactive = 1

    uint32_t id = swio_read_reg(0x7F);
    if (id != 0x00000000 && id != 0xFFFFFFFF)
    {
        return; // 1-wire target responded!
    }

    // 2. Fallback to 2-wire SDI mode (CH32V203 / V208 / V303 / V305 / V307)
    sdi_2wire_mode = 1;
    SWIO_HIGH();

    // Send >64 idle SWCLK pulses with SWDIO HIGH to reset 2-wire SDI state machine
    for (int i = 0; i < 80; i++)
    {
        SWCLK_LOW();
        delay_cycles(4);
        SWCLK_HIGH();
        delay_cycles(4);
    }

    swio_write_reg(0x10, 0x00000001); // DMCONTROL: dmactive = 1
}
