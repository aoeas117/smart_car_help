/*
 * debugger_keyboard.c
 *
 *  Created on: 2025��5��26��
 *      Author: 34843
 */

#include "debugger_keyboard.h"
#include "zf_driver_exti.h"
#include "zf_driver_delay.h"

#include "CH455.h"


static unsigned char   s_key_code;

Key_value_enum  g_key_value;
key_info_enum   g_key_info;

uint8           g_key_exti_flag = 0;

inline static void KEY_Code_To_Value(void)
{
    switch (s_key_code)
    {
    case 0x47:g_key_value = BT_1;break; case 0x4F:g_key_value = BT_2;break; case 0x57:g_key_value = BT_3;break;
    case 0x46:g_key_value = BT_4;break; case 0x4E:g_key_value = BT_5;break; case 0x56:g_key_value = BT_6;break;
    case 0x45:g_key_value = BT_7;break; case 0x4D:g_key_value = BT_8;break; case 0x55:g_key_value = BT_9;break;

    case 0x44:g_key_value = BT_ENTER;break;
    case 0x4C:g_key_value = BT_0;break;
    case 0x54:g_key_value = BT_DOT;break;

    default:g_key_value = BT_NULL;break;
    }
}

inline static void KEY_Code_To_Info(void)
{
    switch (s_key_code)
    {
        case 0x4f : g_key_info = BT_UP;break;
        case 0x4D : g_key_info = BT_DOWN;break;
        case 0x46 : g_key_info = BT_LEFT;break;
        case 0x56 : g_key_info = BT_RIGHT;break;
        case 0x4E : g_key_info = BT_OK;break;
        default :break;
    }
}

void Keyboard_Init(void)
{
    CH455_Init();
    exti_init(ERU_CH6_REQ9_P20_0, EXTI_TRIGGER_FALLING);
}

void Keyboard_Read(void)
{
    s_key_code = CH455_Read();
printf("keycode:%d", s_key_code);

    KEY_Code_To_Value();
    KEY_Code_To_Info();
    s_key_code = 0;

    g_key_exti_flag = 1;
}


