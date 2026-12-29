/**
  ******************************************************************************
  * @file    board_il.c
  * @brief   Hall FOC current loop (Id* = 0, Iq* from speed loop / Watch).
  *          Called by app_stage.c every PWM tick (16 kHz).
  ******************************************************************************
  */
#include "board_il.h"
#include "board_cfg.h"
#include "board_pi.h"
#include "board_svm.h"
#include "board_spd.h"

BoardIl_t g_il;
/* 默认关闭：24V/1000~1500rpm 实测前馈乘实测 iq/id 会把纹波注入 ud，使 iq 波动翻倍、相电流毛刺增多。
   保留 MOTOR_DECOUPLE_EN 编译与 Web 勾选框供手动 A/B 试验；需要默认开启时改回 (MOTOR_DECOUPLE_EN != 0)。 */
volatile uint8_t decouple_user_en = 0u;

/* Runtime PI gains (init from macros); tunable in RAM via Web/Watch for bench tuning. */
volatile int32_t cur_kp_q4 = (int32_t)BOARD_CUR_KP_Q4;
volatile int32_t cur_ki_q8 = (int32_t)BOARD_CUR_KI_STEP_Q8;

/* Current PI integrators in Q8-of-Q15 voltage units (u_q15 = acc >> 8). */
static int32_t s_int_id_q8;
static int32_t s_int_iq_q8;

#if (BOARD_DECOUPLE_EN != 0)
static int16_t s_ff_ud;   /* low-passed d-axis feedforward */
static int16_t s_ff_uq;   /* low-passed q-axis feedforward */
static volatile uint32_t s_ff_k_q16_pack;   /* kd<<16 | kq, Q16 scale */
#endif

/* 1/sqrt(3) in Q16. Used as Clarke beta-axis coefficient. */
#define ONE_DIV_SQRT3_Q16   (37837)

/* -------------------------------------------------------------------------- */
/*                                 初始化 / 复位                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief  初始化电流环：创建 d/q 两个 PI，限幅到 BOARD_IL_PCT_MAX/2。
 *         紧接调用 BoardIl_Reset 清零所有内部状态和前馈。
 */
void BoardIl_Init(void)
{
  s_int_id_q8 = 0;
  s_int_iq_q8 = 0;

  g_il.id = 0;
  g_il.iq = 0;
  g_il.ud_q15 = 0;
  g_il.uq_q15 = 0;
  BoardIl_Reset();
}

/**
 * @brief 每 1 ms 按母线电压更新解耦系数，除法不放入 PWM 电流环。
 * @param udc_raw 母线电压 ADC 计数；低于欠压阈值时将系数清零。
 * @note ωe = 2π·p·n/60；p 为极对数，n 为机械转速（rpm）。
 *       电压满量程 Ubase = Udc/√3；电感参数以 H 参与换算。
 *       Kq 对应 Lq，Kd 对应 Ld；分别存入低、高 16 位。
 */
void BoardIl_UpdateDecoupling(uint16_t udc_raw)
{
#if (BOARD_DECOUPLE_EN != 0)
  uint32_t kq;
  uint32_t kd;

  if (udc_raw < BOARD_UDC_LVP_CNT)
  {
    s_ff_k_q16_pack = 0u;   /* 母线太低关前馈 */
    return;
  }
  kq = BOARD_DECOUPLE_KQ_NUM / (uint32_t)udc_raw;
  kd = BOARD_DECOUPLE_KD_NUM / (uint32_t)udc_raw;
  if (kq > 65535u) kq = 65535u;   /* Q16 上限 */
  if (kd > 65535u) kd = 65535u;
  s_ff_k_q16_pack = (kd << 16) | kq;
#else
  (void)udc_raw;
#endif
}

/**
 * @brief  复位所有 PI 积分、dq 电压输出、电流指令、前馈状态和使能位。
 *         停机或状态切换时调用，防止大积分残留造成重新上电冲击。
 */
void BoardIl_Reset(void)
{
  s_int_id_q8 = 0;
  s_int_iq_q8 = 0;
  g_il.ud_q15 = 0;
  g_il.uq_q15 = 0;
  g_il.id_ref = 0;
  g_il.iq_ref = 0;
  g_il.ud_ff = 0;
  g_il.uq_ff = 0;
  g_il.decouple_en = 0u;
#if (BOARD_DECOUPLE_EN != 0)
  s_ff_ud = 0;
  s_ff_uq = 0;
#endif
}

/* -------------------------------------------------------------------------- */
/*                           Clarke / Park 变换                                */
/* -------------------------------------------------------------------------- */

/**
 * @brief 相电流经 Clarke、Park 变换，得到旋转坐标系电流。
 * @param iu, iv 已扣除零偏的相电流；id, iq 为输出，单位均为 ADC 计数。
 * @param sin_q15, cos_q15 电角度 θ 的正弦、余弦，采用 Q15 定标。
 * @note 三相电流满足 Iu + Iv + Iw = 0，采用幅值不变变换。
 */
RAM_HOT static void Il_ClarkePark(int16_t iu, int16_t iv,
                                 int16_t sin_q15, int16_t cos_q15,
                                 int16_t *id, int16_t *iq)
{
  int32_t clarke_u_term;
  int16_t ialpha;
  int16_t ibeta;

  /* Iα = ⅔·(Iu - Iv/2 - Iw/2) = ⅔·(Iu + Iu/2) = Iu。 */
  ialpha = iu;
  /* Iβ = ⅔·(√3/2)·(Iv - Iw) = (Iu + 2·Iv)/√3。 */
  clarke_u_term = (int32_t)ONE_DIV_SQRT3_Q16 * ((int32_t)iu + ((int32_t)iv << 1));
  ibeta = (int16_t)(clarke_u_term >> 16);

  /* Park：Id = Iα·cosθ + Iβ·sinθ，Iq = -Iα·sinθ + Iβ·cosθ */
  *id = (int16_t)((((int32_t)ialpha * (int32_t)cos_q15) +
                   ((int32_t)ibeta * (int32_t)sin_q15)) >> 15);
  *iq = (int16_t)(((-(int32_t)ialpha * (int32_t)sin_q15) +
                   ((int32_t)ibeta * (int32_t)cos_q15)) >> 15);
#if (BOARD_IQ_SIGN < 0)
  *iq = (int16_t)(-*iq);
#endif
}

/* -------------------------------------------------------------------------- */
/*                           矢量限幅与整数平方根                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief 限制合成电压幅值，优先保留 d 轴电压。
 * @param ud_q15, uq_q15 输入电压请求，返回限幅结果，均为电压计数。
 * @note 令 Umax = BOARD_IL_PCT_MAX/2，满足 Ud² + Uq² ≤ Umax²。
 *       超限时：Uq = sign(Uq)·√(Umax² - Ud²)，仅此分支计算整数平方根。
 */
RAM_FN static void Il_LimitVoltage(int32_t *ud_q15, int32_t *uq_q15)
{
  const int32_t limit = (int32_t)(BOARD_IL_PCT_MAX >> 1);
  uint32_t room;
  uint32_t root;
  uint32_t bit;

  /* Step 1: 单轴钳位，防止 Ud 或 Uq 各自越出 PI 的工作范围 */
  if (*ud_q15 > limit) *ud_q15 = limit;
  else if (*ud_q15 < -limit) *ud_q15 = -limit;
  if (*uq_q15 > limit) *uq_q15 = limit;
  else if (*uq_q15 < -limit) *uq_q15 = -limit;

  /* Step 2: 圆域判断，只有超限时才跑平方根 */
  room = (uint32_t)(limit * limit - *ud_q15 * *ud_q15);
  if ((uint32_t)(*uq_q15 * *uq_q15) <= room) return;

  /* Step 3: 整数 sqrt(room)，d 轴优先，只截 q 轴 */
  root = 0u;
  for (bit = 1u << 28; bit != 0u; bit >>= 2)
  {
    if (room >= root + bit)
    {
      room -= root + bit;
      root = (root >> 1) + bit;
    }
    else
    {
      root >>= 1;
    }
  }
  *uq_q15 = (*uq_q15 < 0) ? -(int32_t)root : (int32_t)root;
}

/* -------------------------------------------------------------------------- */
/*                           反 Park 并生成 uαuβ                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief  Park 逆变换：dq → αβ。
 * @param  ud_q15, uq_q15  输入 d/q 轴电压指令（Q15，同 SVM 计数标度）。
 * @param  sin_q15, cos_q15 同 Il_ClarkePark。
 * @param  ualpha, ubeta    输出 α、β 电压，直接送入 BoardSvm_UsOutAB。
 *
 * 数学公式（Park 逆变换，旋转 -θ）：
 *   U_α = U_d · cos θ - U_q · sin θ
 *   U_β = U_d · sin θ + U_q · cos θ
 *
 * 定点实现：右移 15 是因 sin/cos 为 Q15，保持与正向 Park 同一标度。
 */
RAM_HOT static void Il_InversePark(int16_t ud_q15, int16_t uq_q15,
                                  int16_t sin_q15, int16_t cos_q15,
                                  int16_t *ualpha, int16_t *ubeta)
{
  *ualpha = (int16_t)((((int32_t)ud_q15 * (int32_t)cos_q15) -
                       ((int32_t)uq_q15 * (int32_t)sin_q15)) >> 15);
  *ubeta = (int16_t)((((int32_t)ud_q15 * (int32_t)sin_q15) +
                      ((int32_t)uq_q15 * (int32_t)cos_q15)) >> 15);
}

/* -------------------------------------------------------------------------- */
/*                           解耦前馈子函数（可选编译）                        */
/* -------------------------------------------------------------------------- */

#if (BOARD_DECOUPLE_EN != 0)
/**
 * @brief 计算电流与转速对应的前馈电压计数，不含轴间补偿符号。
 * @param cur 电流计数；rpm 机械转速；k_q16 含电感及母线标度的 Q16 系数。
 * @return U = sign(I·n)·⌊|I·n|·K/65536⌋，结果向零取整。
 * @note 将乘积分为高、低两部分计算，避免使用 64 位乘法。
 */
RAM_FN static int32_t Il_FfTerm(int16_t cur, int16_t rpm, uint16_t k_q16)
{
  int32_t product = (int32_t)cur * (int32_t)rpm;
  uint32_t magnitude = (product < 0) ? (uint32_t)(-product) : (uint32_t)product;
  /* (hi(cur*rpm) * k + lo(cur*rpm) * k 右移 16) */
  uint32_t value = (magnitude >> 16) * (uint32_t)k_q16;

  value += ((magnitude & 65535u) * (uint32_t)k_q16) >> 16;
  return (product < 0) ? -(int32_t)value : (int32_t)value;
}

/**
 * @brief 单独限制前馈幅值，不代替最终的合成电压限幅。
 * @param v 前馈电压请求，单位为电压计数。
 * @return Uff = sign(v)·min(|v|, Uff_max)，Uff_max 为配置的前馈上限。
 */
RAM_FN static int32_t Il_ClampFf(int32_t v)
{
  const int32_t lim = (int32_t)BOARD_DECOUPLE_LIMIT;

  if (v > lim)
  {
    return lim;
  }
  if (v < -lim)
  {
    return -lim;
  }
  return v;
}

/**
 * @brief 平滑前馈电压，减小相邻周期的变化量。
 * @param state 上次输出；target 本次目标，单位均为电压计数。
 * @return 本次滤波输出。
 * @note 理想公式：yₙ = yₙ₋₁ + (xₙ - yₙ₋₁)/8。
 *       实际步长：Δy = sign(e)·⌈|e|/8⌉，e = xₙ - yₙ₋₁。
 *       步长幅值向上取整，不是四舍五入；固定目标为零时可准确归零。
 */
RAM_FN static int16_t Il_FilterFf(int16_t state, int16_t target)
{
  int32_t delta = (int32_t)target - (int32_t)state;

  if (delta > 0) state = (int16_t)(state + ((delta + 7) >> 3));
  else if (delta < 0) state = (int16_t)(state - ((-delta + 7) >> 3));
  return state;
}

/* 放在 Flash（RAM_FN）中执行，避免增加 RAM_HOT 代码段占用；结果直接累加到 ud/uq。 */
RAM_FN static void Il_DecoupleStep(int16_t id, int16_t iq, int32_t *ud_io, int32_t *uq_io)
{
  if (g_il.decouple_en != 0u)
  {
    int16_t rpm = g_spd.speed_fb_rpm;
    uint32_t coefficients = s_ff_k_q16_pack;
    /* kq 在低 16 位，乘 -Iq 得 Ud_ff；kd 在高 16 位，乘 +Id 得 Uq_ff */
    int16_t ff_d = (int16_t)Il_ClampFf(-Il_FfTerm(iq, rpm, (uint16_t)coefficients));
    int16_t ff_q = (int16_t)Il_ClampFf( Il_FfTerm(id, rpm, (uint16_t)(coefficients >> 16)));

    s_ff_ud = Il_FilterFf(s_ff_ud, ff_d);
    s_ff_uq = Il_FilterFf(s_ff_uq, ff_q);
  }
  else
  {
    s_ff_ud = Il_FilterFf(s_ff_ud, 0);
    s_ff_uq = Il_FilterFf(s_ff_uq, 0);
  }
  g_il.ud_ff = s_ff_ud;
  g_il.uq_ff = s_ff_uq;
  *ud_io += (int32_t)s_ff_ud;
  *uq_io += (int32_t)s_ff_uq;
}
#endif

/* -------------------------------------------------------------------------- */
/*                           电流环主步骤（ISR 16 kHz）                        */
/* -------------------------------------------------------------------------- */

/**
 * @brief 每个 PWM 周期执行一次电流环：电流变换 → PI → 前馈 → 限幅 → 反变换 → SVM。
 * @param iu, iv 已扣除零偏的 U、V 相电流，单位为 ADC 计数。
 * @param electrical_angle_q16 电角度，0～65535 对应一个电周期。
 * @note 电流指令取自 g_il.id_ref、g_il.iq_ref；解耦支路按配置和使能位启用。
 *       本路径使用整数运算，母线系数除法由 1 ms 任务完成。
 */
/* Physical current PI in modulation Q15 units (no >>15 on ADC-count error).
   acc_q8 holds integrator voltage Q15 * 256; hard-clamped to the voltage limit. */
RAM_HOT static int32_t Il_PiRaw(int32_t *acc_q8, int32_t err,
                                 int32_t kp_q4, int32_t ki_q8)
{
  const int32_t lim_q8 = ((int32_t)(BOARD_IL_PCT_MAX >> 1)) << 8;
  *acc_q8 += ki_q8 * err;
  if (*acc_q8 > lim_q8)
  {
    *acc_q8 = lim_q8;
  }
  else if (*acc_q8 < -lim_q8)
  {
    *acc_q8 = -lim_q8;
  }
  return ((kp_q4 * err) >> 4) + (*acc_q8 >> 8);
}

RAM_HOT static void Il_WindupBack(int32_t *acc_q8, int32_t diff_q15)
{
  const int32_t lim_q8 = ((int32_t)(BOARD_IL_PCT_MAX >> 1)) << 8;
  /* diff_q15 bounded by +-3*limit (~78642), *128 fits well inside int32 */
  *acc_q8 += diff_q15 * (int32_t)BOARD_CUR_KC_Q8_GAIN;
  if (*acc_q8 > lim_q8)
  {
    *acc_q8 = lim_q8;
  }
  else if (*acc_q8 < -lim_q8)
  {
    *acc_q8 = -lim_q8;
  }
}

RAM_HOT void BoardIl_Step(int16_t iu, int16_t iv, uint16_t electrical_angle_q16)
{
  int32_t sin_cos_pack;
  int16_t sin_q15;
  int16_t cos_q15;
  int16_t id;
  int16_t iq;
  int32_t ud_q15;
  int32_t uq_q15;
  int32_t ud_requested;
  int32_t uq_requested;
  int16_t ualpha;
  int16_t ubeta;
  int32_t kp_q4;
  int32_t ki_q8;

  /* ---- Step 1: sin/cos + Clarke/Park ---- */
  sin_cos_pack = BoardSvm_CalSinCos((int16_t)electrical_angle_q16);
  sin_q15 = (int16_t)(sin_cos_pack >> 16);
  cos_q15 = (int16_t)(sin_cos_pack & 0xFFFF);

  Il_ClarkePark(iu, iv, sin_q15, cos_q15, &id, &iq);
  g_il.id = id;
  g_il.iq = iq;

  /* ---- Step 2: 两路 PI（物理整定增益，1ms 内不变，进 ISR 读一次局部缓存） ---- */
  kp_q4 = cur_kp_q4;
  ki_q8 = cur_ki_q8;
  ud_q15 = Il_PiRaw(&s_int_id_q8, (int32_t)g_il.id_ref - (int32_t)id, kp_q4, ki_q8);
  uq_q15 = Il_PiRaw(&s_int_iq_q8, (int32_t)g_il.iq_ref - (int32_t)iq, kp_q4, ki_q8);
  g_il.ud_ff = 0;
  g_il.uq_ff = 0;

#if (BOARD_DECOUPLE_EN != 0)
  /* 3. 交叉耦合补偿：Ud_ff = -ωe·Lq·Iq，Uq_ff = +ωe·Ld·Id（不含反电动势 ψ 项）。
   *    计算与滤波在 Flash 子函数 Il_DecoupleStep 内完成，关闭使能后前馈平滑衰减至零。
   */
  Il_DecoupleStep(id, iq, &ud_q15, &uq_q15);
#endif

  /* ---- Step 4: 矢量限幅 ----
   * PI 各自已 clamp 到 ±26214；前馈也独立限幅。
   * 合成后再做一次圆域限幅，保证 SVM 输入落在线性区。
   */
  ud_requested = ud_q15;
  uq_requested = uq_q15;
  Il_LimitVoltage(&ud_q15, &uq_q15);

  /* 5. 抗饱和：限幅后的电压与请求电压的差额回灌积分器（Q8 域）。 */
  Il_WindupBack(&s_int_id_q8, ud_q15 - ud_requested);
  Il_WindupBack(&s_int_iq_q8, uq_q15 - uq_requested);
  g_il.ud_q15 = (int16_t)ud_q15;
  g_il.uq_q15 = (int16_t)uq_q15;

  /* ---- Step 6: 反 Park + SVM ---- */
  Il_InversePark((int16_t)ud_q15, (int16_t)uq_q15, sin_q15, cos_q15, &ualpha, &ubeta);
  BoardSvm_UsOutAB(ualpha, ubeta);
}
