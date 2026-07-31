/*
 * debugger_keyboard.h
 *
 *  Created on: 2025Äê5ÔÂ26ÈÕ
 *      Author: 34843
 */

#ifndef CODE_DEBUGER_DEBUGGER_KEYBOARD_H_
#define CODE_DEBUGER_DEBUGGER_KEYBOARD_H_

#include "zf_common_typedef.h"

typedef enum{
    BT_1, BT_2, BT_3, BT_4, BT_5, BT_6, BT_7, BT_8, BT_9, BT_DOT, BT_NULL, BT_0, BT_ENTER,
} Key_value_enum;

typedef enum{
    BT_UP, BT_OK, BT_RIGHT, BT_DOWN, BT_LEFT, BT_FAST,
}key_info_enum;

extern key_info_enum    g_key_info;
extern Key_value_enum   g_key_value;
extern uint8            g_key_exti_flag;

void Keyboard_Init (void);
void Keyboard_Read (void);

#endif /* CODE_OPERATE_OPERATE_KEYBOARD_H_ */


