/**
 ******************************************************************************
 * @file    gas_sensor.c
 * @brief   MQ-2 烟雾气体采集模块实现
 * @note    ADC1 配为单通道扫描、DMA 连续请求后，转换结果由硬件自动写入
 *          s_adc_buf[0]=MQ-2，无需轮询、无阻塞。
 *          2026-12-04：移除 MQ-3 酒精通道（原 ADC1_IN11/PC1）。
 ******************************************************************************
 */
#include "gas_sensor.h"
#include "adc.h"   /* hadc1 */

/* ADC 单通道 DMA 缓冲：[0]=IN10(MQ-2) */
static uint16_t s_adc_buf[1] = {0u};

void GasSensor_Init(void)
{
    /* 循环 DMA：ADC 每完成一轮单通道扫描自动把结果写回缓冲，持续刷新 */
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_buf, 1);
}

uint16_t GasSensor_GetMQ2(void)
{
    return s_adc_buf[0];
}
