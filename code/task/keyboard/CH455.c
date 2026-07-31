#include <CH455.h>

void CH455_I2c_Start(void)
{
    CH455_SDAPin_D_OUT;
    CH455_SCLPin_high;  
    system_delay_us(1);
    CH455_SDAPin_high;  
    system_delay_us(1);
    CH455_SDAPin_low;   
    system_delay_us(1);
    CH455_SCLPin_low;   
    system_delay_us(1);
}
void CH455_I2c_Stop(void)
{
    CH455_SDAPin_D_OUT;
    CH455_SCLPin_low;    
    system_delay_us(1);
    CH455_SDAPin_low;     
    system_delay_us(1);
    CH455_SCLPin_high;   
    system_delay_us(1);
    CH455_SDAPin_high;   
    system_delay_us(1);
}
void CH455_I2c_WrByte (unsigned char IIC_Byte) //IIC����һ���ֽ�
{
    unsigned char i;
    CH455_SDAPin_D_OUT;
    for(i = 0; i < 8; i++)
    {
        if(IIC_Byte & 0x80) CH455_SDAPin_high;   //SDAPin=high;
        else  CH455_SDAPin_low; 
        system_delay_us(1);
        CH455_SCLPin_high;      
        system_delay_us(1);
        CH455_SCLPin_low;      
        system_delay_us(1);
        IIC_Byte<<=1;
    }
    system_delay_us(1);
    CH455_SDAPin_high;          
    system_delay_us(1);
    CH455_SCLPin_high;         
    system_delay_us(1);
    CH455_SCLPin_low;          
    system_delay_us(1);
}
 





unsigned char CH455_I2c_RdByte (void)		//��һ���ֽ�����
{    
    unsigned char i;
	unsigned char bytedata=0;
    CH455_SDAPin_high;      //����������
    system_delay_us(1);
    CH455_SDAPin_D_IN
    ;     //����������Ϊ����ģʽ
    system_delay_us(1);
    CH455_SCLPin_low;
    system_delay_us(1);
    for (i = 0; i < 8; i++)      //��8λ����
    {
        CH455_SCLPin_high;
        system_delay_us(1);
        bytedata <<= 1;
        system_delay_us(1);
        bytedata |= (CH455_SDAPin_IN);
        system_delay_us(1);
        CH455_SCLPin_low;
        system_delay_us(1);
    }
    CH455_SDAPin_D_OUT
    ;            //���������û����ģʽ
    CH455_SDAPin_high;
    system_delay_us(1);
    CH455_SCLPin_high;
    system_delay_us(1);
    CH455_SCLPin_low;
    system_delay_us(1);
    return (bytedata);            //��������
}



void CH455_Write (uint16 cmd)	//д����
{
    CH455_I2c_Start();               //��������
	CH455_I2c_WrByte(((uint8)(cmd>>7)&CH455_I2C_MASK)|CH455_I2C_ADDR);
    CH455_I2c_WrByte((uint8) cmd);     //��������
    CH455_I2c_Stop();                 //��������
}



uint8 CH455_Read (void)		//��ȡ����
{
	uint8 keycode;



    CH455_I2c_Start();                //��������
    CH455_I2c_WrByte((uint8) ((CH455_GET_KEY >> 7) & CH455_I2C_MASK) | 0x01 | CH455_I2C_ADDR);                //��ȡ����
    keycode = CH455_I2c_RdByte();      //��ȡ����
    CH455_I2c_Stop();                //��������
    return keycode;
}
void CH455_Init(void)
{
	CH455_SCLPin_D_OUT;
	CH455_SDAPin_D_OUT;
	CH455_Write( CH455_SYSOFF );
    CH455_Write( CH455_SYSON);  //���������ź�
	CH455_SDAPin_high;
}
