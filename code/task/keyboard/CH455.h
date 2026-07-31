#ifndef _CH455_H__
#define _CH455_H__

#include "zf_driver_gpio.h"
#include "zf_driver_delay.h"

// 矩阵键盘
#define KEYBOARD_EXIT   (ERU_CH6_REQ9_P20_0)
#define KEYBOARD_SCL    (P22_1)
#define KEYBOARD_SDA    (P22_0)
/* ********************************************************************************************* */
#define CH455_SDAPin    KEYBOARD_SDA
#define CH455_SCLPin    KEYBOARD_SCL
#define CH455_EXITPin   KEYBOARD_EXIT

#define	CH455_SCLPin_high			gpio_high(CH455_SCLPin)
#define	CH455_SCLPin_low			gpio_low(CH455_SCLPin)
#define	CH455_SCLPin_D_OUT		   {gpio_set_dir(CH455_SCLPin,GPO,GPO_PUSH_PULL);}	 //  ����SCLPinΪ�������,����˫��I/O���л�Ϊ���
#define	CH455_SDAPin_high			gpio_high(CH455_SDAPin)
#define	CH455_SDAPin_low			gpio_low(CH455_SDAPin)
#define	CH455_SDAPin_IN		  		gpio_get_level(CH455_SDAPin)                   	 //  ��ȡSDAPin�����ƽ
#define	CH455_SDAPin_D_OUT  	   {gpio_set_dir(CH455_SDAPin,GPO,GPO_OPEN_DTAIN);}  	 // ����SDAPinΪ�������,����˫��I/O���л�Ϊ���
#define	CH455_SDAPin_D_IN	       {gpio_set_dir(CH455_SDAPin,GPI,GPI_FLOATING_IN);}	   //	SDAPin= 1   // ����SDAPinΪ���뷽��,����˫��I/O���л�Ϊ����

// ����ϵͳ��������
#define CH455_BIT_ENABLE	0x01		// ����/�ر�λ
#define CH455_BIT_SLEEP		0x04		// ˯�߿���λ
#define CH455_BIT_7SEG		0x08		// 7�ο���λ
#define CH455_BIT_INTENS1	0x10		// 1������
#define CH455_BIT_INTENS2	0x20		// 2������
#define CH455_BIT_INTENS3	0x30		// 3������
#define CH455_BIT_INTENS4	0x40		// 4������
#define CH455_BIT_INTENS5	0x50		// 5������
#define CH455_BIT_INTENS6	0x60		// 6������
#define CH455_BIT_INTENS7	0x70		// 7������
#define CH455_BIT_INTENS8	0x00		// 8������
#define CH455_SYSOFF	    0x0400			        // �ر���ʾ���رռ���
#define CH455_SYSON         ( CH455_SYSOFF | CH455_BIT_ENABLE )	// ������ʾ������
#define CH455_SLEEPOFF	    CH455_SYSOFF	// �ر�˯��
#define CH455_SLEEPON	    ( CH455_SYSOFF | CH455_BIT_SLEEP )	// ����˯��
#define CH455_7SEG_ON	    ( CH455_SYSON | CH455_BIT_7SEG )	// �����߶�ģʽ
#define CH455_8SEG_ON	    ( CH455_SYSON | 0x00 )	        // �����˶�ģʽ
#define CH455_SYSON_4	    ( CH455_SYSON | CH455_BIT_INTENS4 )	// ������ʾ�����̡�4������
#define CH455_SYSON_8	    ( CH455_SYSON | CH455_BIT_INTENS8 )	// ������ʾ�����̡�8������
// ��������������
#define CH455_DIG0		0x1400					// �����λ0��ʾ,�����8λ����
#define CH455_DIG1		0x1500					// �����λ1��ʾ,�����8λ����
#define CH455_DIG2		0x1600					// �����λ2��ʾ,�����8λ����
#define CH455_DIG3		0x1700					// �����λ3��ʾ,�����8λ����
// ��ȡ������������
#define CH455_GET_KEY	        0x0700					// ��ȡ����,���ذ�������
// CH455�ӿڶ���
#define		CH455_I2C_ADDR		0x40			// CH455�ĵ�ַ
#define		CH455_I2C_MASK		0x3E			// CH455�ĸ��ֽ���������

// �����ӳ���
void        CH455_Init (void);              //��ʼ������
uint8       CH455_Read (void);	            // ��CH455��ȡ��������
void        CH455_Write (uint16 cmd);	    // ��CH455������������
uint8       CH455_I2c_RdByte (void);
void 		CH455_I2c_WrByte(unsigned char IIC_Byte);
void 		CH455_I2c_Stop(void);
void 		CH455_I2c_Start(void);

#endif
