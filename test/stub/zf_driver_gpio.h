#ifndef STUB_GPIO_H
#define STUB_GPIO_H
typedef enum { P00_8, P02_7, P15_1, P20_9, P20_13 } gpio_pin_enum;
typedef enum { GPO, GPI } gpio_dir_enum;
typedef enum { GPO_PUSH_PULL, GPI_FLOATING_IN } gpio_mode_enum;
void gpio_init(gpio_pin_enum, gpio_dir_enum, unsigned char, gpio_mode_enum);
void gpio_set_level(gpio_pin_enum, unsigned char);
#endif
