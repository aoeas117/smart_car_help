#include "ano_send.h"
#include "rcp_include.h"

int16_t data_len1[] = {13,9,7,9,13,5,6,8,4,6,6,4,4,4,4};
int16_t data_len2[] = {23,6,12};
int16_t data_len3[] = {20,14,28};

/**
 * @brief 发送数据到上位机(匿名协议)
 * @param [in] type 数据类型，详见DATA_TYPE枚举体
 * @param [in] dat 要发送的数据
**/
void send_ANO_data(enum DATA_TYPE type,int8_t* dat)
{
    char data[40];int16_t temp;
    data[0] = FRAME_HEADER;//帧头
    data[1] = MY_ADDR;//本机地址
    data[2] = PC_ADDR;//上位机地址
    data[3] = type;//功能码，姿态角??
    if(type<=15)
        temp = data_len1[type-1];
    else if(type<0x40)
        temp = data_len2[type-0x30];
    else
        temp = data_len3[type-0x40];
    data[4] = temp&0x00ff;//数据长度
    data[5] = temp>>8;//数据长度

    for(int16_t i=0;i<temp;i++)
    {
        data[6+i] = *(dat + i);
    }

    uint8_t sumcheck = 0;
    uint8_t addcheck = 0;
    for(uint16_t i=0; i < (temp+6); i++)
    {
    sumcheck += data[i]; //从帧头开始，对每一字节进行求和，直到 DATA 区结束
    addcheck += sumcheck; //每一字节的求和操作，进行一次 sumcheck 的累加
    }
    //将计算出来的校验数据写入数据帧
    data[temp+6] = sumcheck;
    data[temp+7] = addcheck;

    //uart_write_bytes(UART_NUM_0,data,15);
    rcp_unparse_highspeed(data,temp+8);
}

/**
 * @brief 姿态数据输出(匿名协议)
 * @param [in] pitch 俯仰角，°
 * @param [in] roll 横滚角，°
 * @param [in] yaw 航向角，°
 * @param [in] sta 数据融合状态0未融合1已融合
**/
void send_ANO_att(float pitch,float roll,float yaw,char sta)
{
    int8_t data[7];
    int16_t temp;
    temp = pitch*100;
    data[0] = temp&0x00ff;
    data[1] = (temp&0xff00)>>8;

    temp = roll*100;
    data[2] = temp&0x00ff;
    data[3] = (temp&0xff00)>>8;

    if(yaw>180)
        temp = (yaw-360)*100;
    else
        temp = yaw*100;
    data[4] = temp&0x00ff;
    data[5] = (temp&0xff00)>>8;
    data[6] = sta;

    send_ANO_data(euler,data);
}

/**
 * @brief 速度数据输出
 * @param [in] v_x 北向速度
 * @param [in] v_y 东向速度
 * @param [in] v_z 地向速度
 **/
void send_ANO_vel(float v_x,float v_y,float v_z)
{
    int8_t data[6];
    int16_t temp;
    temp = v_x*100;
    data[0] = temp&0x00ff;
    data[1] = (temp&0xff00)>>8;

    temp = v_y*100;
    data[2] = temp&0x00ff;
    data[3] = (temp&0xff00)>>8;

    temp = v_z*100;
    data[4] = temp&0x00ff;
    data[5] = (temp&0xff00)>>8;
    send_ANO_data(speed,data);
}

/**
 * @brief 二维位置数据输出
 * @param [in] p_N 北向位置
 * @param [in] p_E 东向位置
 **/
void send_ANO_posXY(float p_N,float p_E)
{
    int8_t data[12];
    int32_t temp;
    temp = p_N*100;
    data[0] = temp&0x000000ff;
    data[1] = (temp&0x0000ff00)>>8;
    data[2] = (temp&0x00ff0000)>>16;
    data[3] = (temp&0xff000000)>>24;

    temp = p_E*100;
    data[4] = temp&0x000000ff;
    data[5] = (temp&0x0000ff00)>>8;
    data[6] = (temp&0x00ff0000)>>16;
    data[7] = (temp&0xff000000)>>24;

    // temp = p_D*100;
    // data[8] = temp&0x000000ff;
    // data[9] = (temp&0x0000ff00)>>8;
    // data[10] = (temp&0x00ff0000)>>16;
    // data[11] = (temp&0xff000000)>>24;//鍗忚??闂?棰?
    send_ANO_data(posXY,data);
}

/**
 * @brief imu原始数据输出
 * @param [in] acc 加速度数据，LSB
 * @param [in] gyro 角速度数据,LSB
 * @param [in] shock_sta 震动状态
 **/
void send_ANO_imu(int16_t acc_x,int16_t acc_y,int16_t acc_z,int16_t gyro_x,int16_t gyro_y,int16_t gyro_z,int8_t shock_sta)
{
    int8_t data[13];
    data[0] = acc_x&0x00ff;
    data[1] = (acc_x&0xff00)>>8;

    data[2] = acc_y&0x00ff;
    data[3] = (acc_y&0xff00)>>8;

    data[4] = acc_z&0x00ff;
    data[5] = (acc_z&0xff00)>>8;

    data[6] = gyro_x&0x00ff;
    data[7] = (gyro_x&0xff00)>>8;

    data[8] = gyro_y&0x00ff;
    data[9] = (gyro_y&0xff00)>>8;

    data[10] = gyro_z&0x00ff;
    data[11] = (gyro_z&0xff00)>>8;

    data[12] = shock_sta;
    send_ANO_data(imu_send,data);
}

/**
 * @brief 高度数据输出
 * @param [in] ALT_BAR 气压计高度，m
 * @param [in] ALT_ADD 附加传感器高度，m
 * @param [in] ALT_FU 融合对地高度，m
 * @param [in] ALT_STA 融合状态
 **/
void send_ANO_height(float ALT_BAR,float ALT_ADD,float ALT_FU,uint8_t ALT_STA)
{
    int8_t data[13];
    int32_t temp;
    temp = ALT_BAR*100;
    data[0] = temp&0x000000ff;
    data[1] = (temp&0x0000ff00)>>8;
    data[2] = (temp&0x00ff0000)>>16;
    data[3] = (temp&0xff000000)>>24;

    temp = ALT_ADD*100;
    data[4] = temp&0x000000ff;
    data[5] = (temp&0x0000ff00)>>8;
    data[6] = (temp&0x00ff0000)>>16;
    data[7] = (temp&0xff000000)>>24;

    temp = ALT_FU*100;
    data[8] = temp&0x000000ff;
    data[9] = (temp&0x0000ff00)>>8;
    data[10] = (temp&0x00ff0000)>>16;
    data[11] = (temp&0xff000000)>>24;

    data[12] = ALT_STA;
    send_ANO_data(height,data);
}

/**
 * @brief 三维位置数据输出
 * @param [in] p_N 北向位置
 * @param [in] p_E 东向位置
 * @param [in] p_D 地向位置
 **/
void send_ANO_pos(float p_N,float p_E,float p_D)
{
    int8_t data[12];
    int32_t temp;
    temp = p_N*1000;
    data[0] = temp&0x000000ff;
    data[1] = (temp&0x0000ff00)>>8;
    data[2] = (temp&0x00ff0000)>>16;
    data[3] = (temp&0xff000000)>>24;

    temp = p_E*1000;
    data[4] = temp&0x000000ff;
    data[5] = (temp&0x0000ff00)>>8;
    data[6] = (temp&0x00ff0000)>>16;
    data[7] = (temp&0xff000000)>>24;

    temp = p_D*1000;
    data[8] = temp&0x000000ff;
    data[9] = (temp&0x0000ff00)>>8;
    data[10] = (temp&0x00ff0000)>>16;
    data[11] = (temp&0xff000000)>>24;
    send_ANO_data(pos,data);
}

/**
 * @brief 磁力计温度输出
 * @param [in] mag 磁力计原始数据
 * @param [in] temperature 温度，单位：摄氏度℃
 * @param [in] mag_sta 磁力计融合状态
*/
void send_ANO_magandtemp (int16_t mag_x, int16_t mag_y, int16_t mag_z, float temperature, uint8_t mag_sta)
{
    int8_t data[9] = {0};
    data[0] = mag_x&0x00ff;
    data[1] = (mag_x&0xff00)>>8;

    data[2] = mag_y&0x00ff;
    data[3] = (mag_y&0xff00)>>8;

    data[4] = mag_z&0x00ff;
    data[5] = (mag_z&0xff00)>>8;

    int16_t temp = temperature*10;
    data[6] = temp&0x00ff;
    data[7] = (temp&0xff00)>>8;

    data[8] = mag_sta;
    send_ANO_data(mag_tmp,data);
}

/**
 * @brief GPS数据输出
 * @param [in] fix_sta 定位状态，UBX 协议的 FIX_STA
 * @param [in] s_sum 卫星数量
 * @param [in] latitude、longitude、height 依次为纬度、经度、高度，单位°
 * @param [in] vel3 NED速度，三维数组，单位m/s
 * @param [in] accuracy3 PDOP定位精度，VACC，SACC(mm) 依次为速度精度、高度精度，0-20000，20000 表示 GPS 信息不可靠，三维数组,输入单位m
*/
void send_ANO_gps (int8_t fix_sta, int8_t s_sum, double latitude, double longitude, float height,float *vel3,float *accuracy3)
{
    int8_t data[23] = {0};
    data[0]=fix_sta;
    data[1]=s_sum;
    int temp = latitude*10000000;
    data[2] = temp&0x000000ff;
    data[3] = (temp&0x0000ff00)>>8;
    data[4] = (temp&0x00ff0000)>>16;
    data[5] = (temp&0xff000000)>>24;
    temp = longitude*10000000;
    data[6] = temp&0x000000ff;
    data[7] = (temp&0x0000ff00)>>8;
    data[8] = (temp&0x00ff0000)>>16;
    data[9] = (temp&0xff000000)>>24;

    char* p = (char*)&height;
    data[10] = *p;
    data[11] = *(p+1);
    data[12] = *(p+2);
    data[13] = *(p+3);

    int16_t velcm;
    for(int i=0;i<3;i++)
    {
        velcm = (int16_t)(vel3[i]*100);
        data[14+i] = velcm&0x00ff;
        data[15+i] = (velcm&0xff00)>>8;
    }

    for(int i=0;i<3;i++)
    {
        temp = accuracy3[i]*10;
        if (temp>200||temp<0)
            temp=200;//限幅
        data[20+i] = (int8_t)temp;
    }
    send_ANO_data(GPS_out,data);
}

/**
 * @brief 控制指令输出
 * @param [in] c_data 控制数据数组，10个通道，依次为ROL，PIT，THR(油门)，YAW，AUX1-6（辅助通道）
*/
void send_ANO_control(int16_t *c_data)
{
    int8_t data[20]={0};
    memcpy(data,c_data,sizeof(data));
    send_ANO_data(remote_control,data);
}

/**
 * @brief imu原始数据float输出
 * @param [in] acc 加速度数据，LSB
 * @param [in] gyro 角速度数据,LSB
 * @param [in] v_odom 里程计输出速度
 **/
void send_ANO_imuf(float acc_x,float acc_y,float acc_z,float gyro_x,float gyro_y,float gyro_z,float v_odom)
{
    int8_t *data;float temp[] = {acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z, v_odom};
    data = (int8_t*)temp;
    send_ANO_data(imu_float,data);
}
