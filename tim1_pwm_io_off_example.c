/*
 * YS32MD220 TIM1 六路 PWM 驱动 IO 关闭例程。
 * 独立示例，不加入工程，不自动调用。
 * 引脚依据当前板级配置：PA8、PA9、PA10、PA11、PA12、PA15。
 * 仅适用于驱动输入低电平为关闭的接法；需核实实际板级有效电平。
 */
#include "ys32md220.h"

/**
 * @brief 关闭 TIM1 三路主输出及三路互补输出，并将对应 IO 固定为低电平。
 * @note 调用前必须停止电机控制任务，防止中断重新使能 PWM。
 *       保留 TIM1 计数器与 CH4 配置，不关闭定时器时钟。
 *       本函数解除 GPIO 复用；恢复 PWM 前需重新配置六路 GPIO 的 AF。
 *       不修改工程中的运行状态变量，也不替代工程自身的停机状态机。
 */
void TIM1_PWM_IO_OffExample(void)
{
  GPIO_InitTypeDef gpio;
  const uint16_t pins = GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 |
                        GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_15;
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
  RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_GPIOA, ENABLE);

  /* 先关闭主输出及自动输出使能，防止 Break 解除后自动恢复。 */
  TIM1->BDTR &= ~(uint32_t)(TIM_BDTR_MOE | TIM_BDTR_AOE);

  /* 关闭 CH1/CH1N、CH2/CH2N、CH3/CH3N， 保留 C H4。 */
  TIM1->CCER &= ~(uint32_t)(TIM_CCER_CC1E | TIM_CCER_CC1NE |
                             TIM_CCER_CC2E | TIM_CCER_CC2NE |
                             TIM_CCER_CC3E | TIM_CCER_CC3NE);

  /* 先预置输出锁存器为低，再从 AF 切换为推挽输出，避免输出高脉冲。 */
  GPIO_ResetBits(GPIOA, pins);
  gpio.GPIO_Pin = pins;
  gpio.GPIO_Mode = GPIO_Mode_OUT;
  gpio.GPIO_Speed = GPIO_Speed_VeryHigh;
  gpio.GPIO_OType = GPIO_OType_PP;
  gpio.GPIO_PuPd = GPIO_PuPd_DOWN;
  GPIO_Init(GPIOA, &gpio);

  __set_PRIMASK(primask);
}
