#include "alg_filter.h"

/*XYZ三轴卡尔曼滤波器*/
void XYZ_Kalman_Init(XYZ_Kalman_Filter_t *filter, float a, float b, float h)
{
    filter->A = a;
    filter->B = b;
    filter->H = h;

    //初始化数组和矩阵实例
    for (int i = 0; i < 3; i++) {
        filter->P[i] = 1.0f; // 初始估计误差协方差
        filter->Out[i] = 0.0f; // 初始滤波输出
        filter->Q[i] = 0.1f; // 过程噪声协方差
        filter->R[i] = 1.0f; // 测量噪声协方差
    }

    // 初始化矩阵实例
    arm_mat_init_f32(&filter->mat_P, 1, 1, filter->P);   
    arm_mat_init_f32(&filter->mat_Q, 1, 1, filter->Q);
    arm_mat_init_f32(&filter->mat_R, 1, 1, filter->R);
}

void XYZ_Kalman_Calculate(XYZ_Kalman_Filter_t *filter)
{
    float32_t A_squared = filter->A * filter->A;
    float32_t temp_innovation[3];

    // 1. 状态预测
    arm_scale_f32(filter->Out, filter->A, filter->Out, 3);

    // 2. 协方差预测与增益计算
    for(int i = 0; i < 3; i++) {
        filter->_P[i] = A_squared * filter->P[i] + filter->Q[i];
    }
    // 3. 批量计算增益和更新输出
    for(int i = 0; i < 3; i++) {
        float32_t denominator = filter->H * filter->H * filter->_P[i] + filter->R[i];
        filter->G[i] = (filter->H * filter->_P[i]) / denominator;
    }
    // 4. 批量更新输出和协方差
    
    arm_scale_f32(filter->Out, filter->H, temp_innovation, 3); // H * Out
    arm_sub_f32(filter->Now, temp_innovation, temp_innovation, 3); // Now - H * Out

    for (int i = 0; i < 3; i++) {
        filter->Out[i] = filter->Out[i] + filter->G[i] * temp_innovation[i]; // Out + G * (Now - H * Out)
        filter->P[i] = (1.0f - filter->G[i] * filter->H) * filter->_P[i]; // P = (1 - G * H) * P_predict
    }
}
