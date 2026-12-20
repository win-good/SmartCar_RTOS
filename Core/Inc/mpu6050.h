/**
 ******************************************************************************
 * @file    mpu6050.h
 * @brief   MPU6050 驱动接口（I2C1：PB6=SCL / PB7=SDA，地址 0x68）
 * @note    硬件核对：开发板原理图中 I2C1(PB6/PB7) 仅被板载 EEPROM 占用，
 *          与 EEPROM(0xA0) 地址不冲突，可并联挂载 MPU6050(0xD0)。
 * 实际读取：仅陀螺 Y 轴（安装方式 Y 轴垂直车体=转向轴）积分得累积偏航 yaw；
 *          加速度计仅配置 ±2g 量程、数据未读取（无加速度计速度补偿）。
 * 2026-12-20 起 yaw 不参与运动控制（去陀螺仪纠偏），仅作遥测显示；
 *          简化方案不上 DMP：gyro 积分 + 停车时上层显式 ResetYaw。
 ******************************************************************************
 */
#ifndef __MPU6050_H
#define __MPU6050_H

#include "main.h"
#include <stdint.h>

/**
 * @brief  初始化：唤醒 MPU6050，陀螺仪 ±500°/s、加速度 ±2g
 * @retval 1=成功 0=失败（I2C 无应答）
 */
uint8_t MPU6050_Init(void);

/**
 * @brief  读取一次数据并更新内部航向积分
 * @param  dt_ms 距上次调用的间隔（ms）
 * @param  out_yaw_deg10  累积偏航角 ×10（右转为正）
 * @param  out_gz_dps10   Z 轴角速度 ×10（°/s ×10）
 * @retval 1=读取成功 0=失败（数据保持上次值）
 */
uint8_t MPU6050_Update(uint32_t dt_ms, int16_t *out_yaw_deg10, int16_t *out_gz_dps10);

/**
 * @brief  航向角清零（静止锚定/出发前调用）
 */
void MPU6050_ResetYaw(void);

/**
 * @brief  I2C1 总线自救（2026-08-28 新增，OLED.c 同款 9 脉冲方案）
 * @note   复位瞬间 SDA 可能被从机拉死 → I2C1 BUSY → 所有事务失败。
 *         拨 9 个 SCL 脉冲逼从机释放 SDA + 手动 STOP + 外设 DeInit/Init。
 *         供传感任务在 MPU 连续失败时调用。
 */
void MPU6050_BusRecovery(void);

/**
 * @brief  任务上下文初始化（2026-08-28 新增）
 * @note   先做总线自救再发配置序列；失败不阻塞，返回 0 由调用方周期重试。
 */
uint8_t MPU6050_TaskInit(void);

#endif /* __MPU6050_H */
