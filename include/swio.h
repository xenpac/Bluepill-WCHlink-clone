// swio.h
#pragma once

#include <stdint.h>

void     swio_init(void);
void     swio_reset_target(void);
void     swio_write_reg(uint8_t addr, uint32_t data);
uint32_t swio_read_reg(uint8_t addr);
uint8_t  swio_is_2wire(void);