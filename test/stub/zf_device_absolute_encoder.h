#ifndef STUB_ABSENC_H
#define STUB_ABSENC_H
#include <stdint.h>
#include <stdbool.h>
typedef enum { SPI_0 } spi_index_enum;
typedef enum { SPI0_MOSI_P20_14 } spi_mosi_pin_enum;
typedef enum { SPI0_MISO_P20_12 } spi_miso_pin_enum;
typedef enum { SPI0_SCLK_P20_11 } spi_sclk_pin_enum;
uint8_t absolute_encoder_init(void);
float absolute_encoder_get_angle(void);
#endif
