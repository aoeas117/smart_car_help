#include <control_fuzzy.h>
#include <math.h>


/*****************************
 *  模糊 PID
 ****************************/

typedef enum MembershipDegree{
    NB = -3, NM = -2, NS = -1, ZO = 0, PS = 1, PM = 2, PB=3,
}MembershipDegree;

// 定义模糊规则表
const MembershipDegree kp_list[7][7] ={
    {PB, PB, PM, PM, PS, ZO, ZO},
    {PB, PB, PM, PS, PS, ZO, NS},
    {PM, PM, PM, PS, ZO, NS, NS},
    {PM, PM, PS, ZO, NS, NM, NM},
    {PS, PS, ZO, NS, NS, NM, NM},
    {PS, ZO, NS, NM, NM, NM, NB},
    {ZO, ZO, NM, NM, NM, NB, NB}
};

const MembershipDegree ki_list[7][7] ={
    {NB, NB, NM, NM, NS, ZO, ZO},
    {NB, NB, NM, NS, NS, ZO, ZO},
    {NB, NM, NS, NS, ZO, PS, PS},
    {NM, NM, NS, ZO, PS, PM, PM},
    {NM, NS, ZO, PS, PS, PM, PB},
    {ZO, ZO, PS, PS, PM, PB, PB},
    {ZO, ZO, PS, PM, PM, PB, PB}
};

const MembershipDegree kd_list[7][7] ={
    {PS, NS, NB, NB, NB, NM, PS},
    {PS, NS, NB, NM, NM, NS, ZO},
    {ZO, NS, NM, NM, NS, NS, ZO},
    {ZO, NS, NS, NS, NS, NS, ZO},
    {ZO, ZO, ZO, ZO, ZO, ZO, ZO},
    {PB, PS, PS, PS, PS, PS, PB},
    {PB, PM, PM, PM, PS, PS, PB}
};

static const MembershipDegree membership_values[7] = {NB,NM,NS,ZO,PS,PB}; 

static float get_mapped(float data, float data_max, float data_min)
{
    data = membership_values[0] + data / (data_max - data_min) * (membership_values[6] - membership_values[0]);
    
    return (data < membership_values[0])? membership_values[0]:
           (data > membership_values[6])? membership_values[6]:
            data;
}
void fuzzification(Fuzzy_t* fuzzy,float error)
{
    // 更新误差计算
    fuzzy->error_pre = fuzzy->error_now;
    fuzzy->error_now = error;
    fuzzy->error_det = error - fuzzy->error_pre;

    // 更新映射
    fuzzy->error_now_mapped = get_mapped(fuzzy->error_now,fuzzy->error_now_max,fuzzy->error_now_min);
    fuzzy->error_det_mapped = get_mapped(fuzzy->error_det,fuzzy->error_det_max,fuzzy->error_det_min);

    // 更新模糊隶属度和索引
    for(unsigned int i = 0; i < 6; i++)
    {
        if(fuzzy->error_now_mapped <= membership_values[i+1])
        {
            fuzzy->now_gardmembership[0] = membership_values[i+1] - fuzzy->error_now_mapped;
            fuzzy->now_gardmembership[1] = fuzzy->error_now_mapped - membership_values[i+1];
            fuzzy->now_gard_index[0] = i;
            fuzzy->now_gard_index[1] = i+1;
            break;
        }
    }
    for(unsigned int i = 0; i < 6; i++)
    {
        if(fuzzy->error_det_mapped <= membership_values[i+1])
        {
            fuzzy->det_gardmembership[0] = membership_values[i+1] - fuzzy->error_det_mapped;
            fuzzy->det_gardmembership[1] = fuzzy->error_det_mapped - membership_values[i+1];
            fuzzy->det_gard_index[0] = i;
            fuzzy->det_gard_index[1] = i+1;
            break;
        }
    }

}

static float get_output_mapped(Fuzzy_t* fuzzy,const MembershipDegree list[7][7])
{
    float output_mapped = fuzzy->now_gardmembership[0]* fuzzy->det_gardmembership[0]* list[fuzzy->now_gard_index[0]][fuzzy->det_gard_index[0]]
                        + fuzzy->now_gardmembership[0]* fuzzy->det_gardmembership[1]* list[fuzzy->now_gard_index[0]][fuzzy->det_gard_index[1]]
                        + fuzzy->now_gardmembership[1]* fuzzy->det_gardmembership[0]* list[fuzzy->now_gard_index[1]][fuzzy->det_gard_index[0]]
                        + fuzzy->now_gardmembership[1]* fuzzy->det_gardmembership[1]* list[fuzzy->now_gard_index[1]][fuzzy->det_gard_index[1]];
    return output_mapped;
}
void defuzzification(Fuzzy_t* fuzzy)
{
    float kp_output = get_output_mapped(fuzzy,kp_list);
    float ki_output = get_output_mapped(fuzzy,ki_list);
    float kd_output = get_output_mapped(fuzzy,kd_list);

    *(fuzzy->kp) = (kp_output - NB)*(fuzzy->kp_max - fuzzy->kp_min) / (PB - NB) + fuzzy->kp_min;
    *(fuzzy->ki) = (ki_output - NB)*(fuzzy->ki_max - fuzzy->ki_min) / (PB - NB) + fuzzy->ki_min;
    *(fuzzy->kd) = (kd_output - NB)*(fuzzy->kd_max - fuzzy->kd_min) / (PB - NB) + fuzzy->kd_min;
}

void Fuzzy_init(Fuzzy_t* fuzzy, PID_t* pid,float now_max, float now_min, float det_max, float det_min,
                float kp_max, float kp_min, float ki_max, float ki_min, float kd_max, float kd_min)
{
    fuzzy->error_now_max = now_max;
    fuzzy->error_now_min = now_min;   

    fuzzy->error_det_max = det_max;
    fuzzy->error_det_min = det_min;

    fuzzy->error_now  = 0;
    fuzzy->error_pre = 0;
    fuzzy->error_det = 0;

    fuzzy->error_now_mapped = 0;
    fuzzy->error_det_mapped = 0;
    
    fuzzy->kp_max = kp_max;
    fuzzy->kp_min = kp_min;
    fuzzy->ki_max = ki_max;
    fuzzy->ki_min = ki_min; 
    fuzzy->kd_max = kd_max;
    fuzzy->kd_min = kd_min;

    fuzzy->kp = &(pid->kp);
    fuzzy->ki = &(pid->ki);
    fuzzy->kd = &(pid->kd);

    fuzzy->now_gard_index[0] = -1;
    fuzzy->now_gard_index[1] = -1;
    fuzzy->now_gardmembership[0] = -1;
    fuzzy->now_gardmembership[1] = -1;

    fuzzy->det_gard_index[0] = -1;
    fuzzy->det_gard_index[1] = -1;
    fuzzy->det_gardmembership[0] = -1;
    fuzzy->det_gardmembership[1] = -1;
}
