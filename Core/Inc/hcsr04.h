/**
 ******************************************************************************
 * @file    hcsr04.h
 * @brief   HC-SR04 四路超声波驱动（GPIO 轮询测脉宽为主，TIM5 捕获并行备用）
 * @note    引脚分配（对齐《毕设引脚分配表 V2》）：
 *            - 触发 Trig：PE2=前 / PE3=左 / PE4=右 / PE5=后（CubeMX Label HCSR04Q/Z/Y/H）
 *            - 回波 Echo：PA0~PA3 → TIM5_CH1~CH4
 *          2026-08-28 起主路径为 GPIO 读电平+DWT 计时测脉宽（绕开 PA2/PA3
 *          5V 钳位致捕获失效），TIM5 输入捕获并行工作互不干扰；d(cm)=脉宽us/58，
 *          超量程/未完成返回 HCSR04_INVALID_CM(0xFFFF)。
 ******************************************************************************
 */
#ifndef __HCSR04_H__
#define __HCSR04_H__

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 传感器索引（前/左/右/后） */
typedef enum
{
  HCSR04_FRONT = 0,
  HCSR04_LEFT  = 1,
  HCSR04_RIGHT = 2,
  HCSR04_BACK  = 3,
  HCSR04_NUM   = 4
} HCSR04_Index_t;

/* 无效/超量程距离标记（与 App 层 SensorData_t 约定一致） */
#define HCSR04_INVALID_CM   0xFFFFu
/* 最大有效量程(cm)，超过视为无效（HC-SR04 标称 2~400cm） */
#define HCSR04_MAX_RANGE_CM 400u

/* ============================ 四路超声偏移/增益校准（2026-12-20 引出） ============================
 * 校准模型（仿射，先加偏移再乘增益）：校准后cm = (原始cm + OFFSET_CM) * GAIN_PCT / 100
 *   OFFSET_CM：加性偏移(cm)，可正可负；补偿模块固定延时、安装位置/参考面差异。
 *   GAIN_PCT ：比例增益(%)，100=不缩放；补偿声速/温度/个体差异引起的比例误差。
 * 调参位置：本文件下方 8 个宏（前/左/右/后 各 OFFSET+GAIN），改后重编译即可。
 * 默认 0/100 = 不校准（与旧版行为一致）。两点标定法求 GAIN/OFFSET 见交付说明。 */
#define HCSR04_CAL_FRONT_OFFSET_CM   0     /* 前：加性偏移 cm */
#define HCSR04_CAL_FRONT_GAIN_PCT    100   /* 前：比例增益 %  */
#define HCSR04_CAL_LEFT_OFFSET_CM    0     /* 左：加性偏移 cm */
#define HCSR04_CAL_LEFT_GAIN_PCT     100   /* 左：比例增益 %  */
#define HCSR04_CAL_RIGHT_OFFSET_CM   0     /* 右：加性偏移 cm */
#define HCSR04_CAL_RIGHT_GAIN_PCT    100   /* 右：比例增益 %  */
#define HCSR04_CAL_BACK_OFFSET_CM    0     /* 后：加性偏移 cm */
#define HCSR04_CAL_BACK_GAIN_PCT     100   /* 后：比例增益 %  */

void     HCSR04_Init(void);
void     HCSR04_Trigger(HCSR04_Index_t idx);
uint16_t HCSR04_GetDistanceCm(HCSR04_Index_t idx); /* 最近一次测量，无效返回 0xFFFF */
int32_t  HCSR04_GetPulseUs(HCSR04_Index_t idx);    /* 原始回波脉宽(us)，无效返回 -1 */

#ifdef __cplusplus
}
#endif

#endif /* __HCSR04_H__ */
