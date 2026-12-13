/*
 * =========================================================================
 * sfun_mpc_controller.c  (自包含单文件详尽注释版)
 *
 * 三相表贴式永磁同步电机（SPMSM）有限控制集模型预测控制（FCS-MPC）
 * Level-2 MATLAB/Simulink C-MEX S-Function
 *
 * 【架构总览】
 * 本文件将原 src/ 目录下 9 个 C/H 文件合并为单个自包含源码，在 MATLAB 中
 * 直接执行 `mex sfun_mpc_controller.c` 即可编译，无需额外头文件或路径参数。
 * 内部按执行逻辑划分为 6 个清晰模块：
 *   1. 默认物理与控制参数（电机、逆变器、MPC 权重、速度环 PI）
 *   2. 两电平三相逆变器（2L-VSI）8 矢量电压映射与损耗/效率监测模型
 *   3. 外环速度 PI 控制器（1 kHz，含 100 Hz 测速低通滤波 + 条件积分抗饱和）
 *   4. 内环 FCS-MPC 核心算法（20 kHz，含 1 拍计算延时补偿 + 8 矢量两步预测）
 *   5. 双闭环系统步进封装（20:1 降采样调度 + 遥测结构体填充）
 *   6. Simulink Level-2 C-MEX S-Function 标准回调接口
 *
 * 【Simulink 模块端口定义】
 * 参数 (2 个):
 *   Param 0 : Ts            - 离散控制采样周期 (s)，默认 50e-6 (20 kHz)
 *   Param 1 : CtrlParamVec  - 7 元素控制参数向量:
 *                             [w_id, w_iq, w_sw, w_cmv, spd_kp, spd_ki, iq_max]
 *
 * 输入 (Port 0, 宽度 7):
 *   u[0..2] : [i_a, i_b, i_c]   实测三相定子电流 (A)
 *   u[3]    : theta_e           实测转子电角度 (rad)
 *   u[4]    : omega_m_rpm       实测转子机械转速 (RPM)
 *   u[5]    : speed_ref_rpm     目标机械转速指令 (RPM)
 *   u[6]    : v_dc              当前直流母线电压 (V)
 *
 * 输出 (Port 0, 宽度 14):
 *   y[0..2] : [Sa, Sb, Sc]      本拍施加的三相桥臂离散开关状态 {0, 1}
 *   y[3]    : opt_vector        本拍施加的电压矢量编号 (0..7)
 *   y[4..5] : [id, iq]          实测同步旋转坐标系 d-q 电流 (A)
 *   y[6..7] : [id_ref, iq_ref]  参考 d-q 电流 (A)，其中 id_ref=0 (MTPA)
 *   y[8]    : torque_elec       控制器估算的瞬时电磁转矩 T_e (N*m)
 *   y[9]    : v_cm              逆变器瞬时共模电压 V_cm (V)
 *   y[10]   : p_loss            逆变器瞬时总损耗 (导通 + 开关) (W)
 *   y[11]   : efficiency        逆变器滑动平均电转换效率 (%)
 *   y[12]   : f_sw              逆变器低通平滑平均开关频率 (Hz)
 *   y[13]   : min_cost          本拍 8 矢量寻优得到的最小代价值 J_opt
 * =========================================================================
 */

#define S_FUNCTION_NAME  sfun_mpc_controller
#define S_FUNCTION_LEVEL 2

#include "simstruc.h"   /* MATLAB/Simulink S-Function 核心结构体与宏定义 */
#include <stdint.h>     /* 固定宽度整数类型 uint8_t / uint32_t */
#include <stdbool.h>    /* 布尔类型 bool / true / false */
#include <stddef.h>     /* NULL 定义 */
#include <math.h>       /* sinf / cosf / fabsf / isfinite 等数学函数 */
#include <float.h>      /* FLT_MAX（寻优初始化极大值） */
#include <string.h>     /* memset（结构体清零） */

/* 兼容 Windows MSVC 编译器未默认定义 M_PI 的情况 */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* =========================================================================
 * 1. 默认物理与控制参数（与 run_mpc_sim.m 保持一致）
 *    说明：电机内部预测模型参数在编译期固定；MPC 权重与速度环 PI 参数
 *          会在 mdlStart 中优先读取 Simulink 传入的 CtrlParamVec 覆盖。
 * ========================================================================= */
/* 1.1 表贴式永磁同步电机（100 W SPMSM，Ld = Lq）电气参数 */
#define MOTOR_RS                  0.50f       /* 定子相电阻 Rs (Ohm) */
#define MOTOR_LD                  0.0010f     /* d 轴定子电感 Ld (H，1.0 mH) */
#define MOTOR_LQ                  0.0010f     /* q 轴定子电感 Lq (H，表贴式 Ld = Lq) */
#define MOTOR_FLUX                0.015f      /* 转子永磁体磁链 psi_f (Wb，15 mWb) */
#define MOTOR_POLE_PAIRS          4           /* 电机极对数 p（omega_e = p * omega_m） */
#define MOTOR_PEAK_CURRENT        12.0f       /* 最大允许瞬时定子电流幅值 (A)，用于过流约束 */

/* 1.2 两电平三相电压源逆变器（2L-VSI）功率级损耗模型参数 */
#define VSI_VBUS_NOMINAL          24.0f       /* 标称直流母线电压 V_dc (V) */
#define VSI_RDS_ON                0.012f      /* MOSFET 导通电阻 R_ds(on) (Ohm，12 mOhm) */
#define VSI_RISE_TIME_NS          25.0e-9f    /* 开关管开通上升时间 t_rise (s，25 ns) */
#define VSI_FALL_TIME_NS          20.0e-9f    /* 开关管关断下降时间 t_fall (s，20 ns) */

/* 1.3 内环 FCS-MPC 默认采样周期与多目标代价函数权重 */
#define MPC_TS                    50.0e-6f    /* 电流内环执行周期 Ts (50 us -> 20 kHz) */
#define MPC_WEIGHT_ID             1.0f        /* d 轴电流跟踪误差平方项权重 lambda_d */
#define MPC_WEIGHT_IQ             1.0f        /* q 轴转矩电流跟踪误差平方项权重 lambda_q */
#define MPC_WEIGHT_SW             0.045f      /* 桥臂换相次数惩罚权重 lambda_sw（降开关频率） */
#define MPC_WEIGHT_CMV            0.020f      /* 共模电压抑制惩罚权重 lambda_cmv */
#define MPC_WEIGHT_OVERCURRENT    1000.0f     /* 过流硬势垒罚系数（预测超限时施加极大代价） */

/* 1.4 外环速度 PI 控制器默认参数（1 kHz，即每 20 个内环拍执行 1 次） */
#define SPEED_LOOP_TS             0.0010f     /* 速度外环采样周期 (1.0 ms -> 1 kHz) */
#define SPEED_KP                  0.045f      /* 速度环比例增益 Kp (A / RPM) */
#define SPEED_KI                  0.80f       /* 速度环积分增益 Ki (A / (RPM*s)) */
#define SPEED_MAX_TORQUE_CURRENT  8.0f        /* 速度环输出 q 轴电流限幅 (A，[-8, +8]) */

/* 1.5 常用浮点数学常量（避免循环内重复除法） */
#define TWO_THIRDS                (0.6666666667f) /* 2/3，幅值不变 Clarke 变换系数 */
#define TWO_PI                    (6.2831853072f) /* 2*pi */

/* =========================================================================
 * 2. 两电平逆变器（2L-VSI）矢量映射与功率损耗/效率模型
 * ========================================================================= */

/** 三相离散开关状态 (Sa, Sb, Sc) ∈ {0, 1}^3：1=上管导通接 V_dc，0=下管导通接 GND */
typedef struct {
    uint8_t sa;
    uint8_t sb;
    uint8_t sc;
} InverterSwitchState_t;

/** 逆变器实时状态、损耗与效率监测结构体 */
typedef struct {
    float v_dc;                          /* 当前有效直流母线电压 (V) */
    InverterSwitchState_t current_state; /* 当前已施加到电机的开关状态 */
    uint32_t total_commutations;         /* 累计桥臂换相总次数 */
    float switching_freq_hz;             /* 低通平滑后的 6 管等效平均开关频率 (Hz) */
    float p_conduction;                  /* 瞬时 MOSFET 导通损耗 (W) */
    float p_switching;                   /* 瞬时开关换相损耗 (W) */
    float p_total_loss;                  /* 瞬时逆变器总损耗 = 导通 + 开关 (W) */
    float p_out_avg;                     /* 一阶滑动平均输出有功功率 (W) */
    float p_loss_avg;                    /* 一阶滑动平均总损耗 (W) */
    float efficiency;                    /* 基于滑动平均功率估算的转换效率 (0..100%) */
    float common_mode_voltage;           /* 相对直流母线中点的瞬时共模电压 V_cm (V) */
    float v_alpha;                       /* 静止 alpha 轴输出电压 (V) */
    float v_beta;                        /* 静止 beta 轴输出电压 (V) */
    float v_a_neutral;                   /* A 相对电机星型中性点相电压 v_an (V) */
    float v_b_neutral;                   /* B 相对电机星型中性点相电压 v_bn (V) */
    float v_c_neutral;                   /* C 相对电机星型中性点相电压 v_cn (V) */
} Inverter2LVSI_t;

/* 两电平三相逆变器全部 8 个基本离散空间电压矢量表：
 *   - V0 (000) / V7 (111)：零矢量，输出线/相电压均为 0，共模电压为 -V_dc/2 和 +V_dc/2；
 *   - V1..V6：6 个等间隔 60° 的有效矢量，幅值均为 (2/3)*V_dc，共模电压为 ±V_dc/6。 */
static const InverterSwitchState_t INVERTER_VECTORS[8] = {
    {0, 0, 0}, /* V0: 零矢量（全下管导通），V_cm = -V_dc/2 */
    {1, 0, 0}, /* V1: 有效矢量，空间相角   0° */
    {1, 1, 0}, /* V2: 有效矢量，空间相角  60° */
    {0, 1, 0}, /* V3: 有效矢量，空间相角 120° */
    {0, 1, 1}, /* V4: 有效矢量，空间相角 180° */
    {0, 0, 1}, /* V5: 有效矢量，空间相角 240° */
    {1, 0, 1}, /* V6: 有效矢量，空间相角 300° */
    {1, 1, 1}  /* V7: 零矢量（全上管导通），V_cm = +V_dc/2 */
};

/** 初始化逆变器监测结构体，清零历史统计并设定标称母线电压 */
static void inverter_init(Inverter2LVSI_t* inv, float v_dc_nominal) {
    memset(inv, 0, sizeof(*inv));
    inv->v_dc = (v_dc_nominal > 0.0f) ? v_dc_nominal : VSI_VBUS_NOMINAL;
}

/** 更新实时母线电压（对 <= 1V 或 NaN/Inf 异常值做保护忽略） */
static void inverter_set_vdc(Inverter2LVSI_t* inv, float v_dc) {
    if (v_dc > 1.0f && isfinite(v_dc)) {
        inv->v_dc = v_dc;
    }
}

/**
 * @brief 根据开关状态 (Sa, Sb, Sc) 与母线电压 V_dc，计算逆变器输出电压。
 *
 * 推导：
 *   1. 三相桥臂中点对负母线电位：v_ag = Sa*V_dc, v_bg = Sb*V_dc, v_cg = Sc*V_dc
 *   2. 三相对称星型负载中性点电位：v_ng = (v_ag + v_bg + v_cg) / 3
 *   3. 电机相电压：v_an = v_ag - v_ng（其余两相同理）
 *   4. 幅值不变 Clarke 变换化简：
 *        v_alpha = (V_dc / 3) * (2*Sa - Sb - Sc)
 *        v_beta  = (V_dc / sqrt(3)) * (Sb - Sc)
 *   5. 共模电压（相对虚拟母线中点 V_dc/2）：v_cm = v_ng - 0.5*V_dc
 */
static void inverter_get_voltages(const InverterSwitchState_t* state, float v_dc,
                                  float* v_alpha, float* v_beta,
                                  float* v_an, float* v_bn, float* v_cn,
                                  float* v_cm) {
    float v_ag = (float)state->sa * v_dc;
    float v_bg = (float)state->sb * v_dc;
    float v_cg = (float)state->sc * v_dc;
    float v_ng = (v_ag + v_bg + v_cg) * (1.0f / 3.0f);

    if (v_an) *v_an = v_ag - v_ng;
    if (v_bn) *v_bn = v_bg - v_ng;
    if (v_cn) *v_cn = v_cg - v_ng;
    if (v_alpha) {
        *v_alpha = (v_dc * (1.0f / 3.0f)) * (2.0f * (float)state->sa - (float)state->sb - (float)state->sc);
    }
    if (v_beta) {
        *v_beta = (v_dc * 0.577350269f) * ((float)state->sb - (float)state->sc);
    }
    if (v_cm) {
        *v_cm = v_ng - (0.5f * v_dc);
    }
}

/** 计算两个开关状态之间的汉明距离（即需要发生翻转的桥臂个数，范围 0..3） */
static uint8_t inverter_commutation_distance(InverterSwitchState_t s1, InverterSwitchState_t s2) {
    uint8_t dist = 0;
    if (s1.sa != s2.sa) dist++;
    if (s1.sb != s2.sb) dist++;
    if (s1.sc != s2.sc) dist++;
    return dist;
}

/**
 * @brief 在逆变器上施加本拍开关状态，更新开关频率、损耗、输出电压与转换效率。
 */
static void inverter_apply_state(Inverter2LVSI_t* inv, InverterSwitchState_t next_state,
                                 float i_a, float i_b, float i_c, float dt) {
    if (dt <= 0.0f) return;

    /* 1. 统计桥臂换相次数并估算 6 管等效平均开关频率：
     *    单个开关管完成一次开+关对应 2 次桥臂换相，3 相共 6 次换相对应全桥平均开关 1 次，
     *    因此瞬时等效开关频率 f_inst = delta_sw / (6 * dt)，再经 0.98/0.02 指数平滑。 */
    uint8_t delta_sw = inverter_commutation_distance(inv->current_state, next_state);
    inv->total_commutations += delta_sw;

    float inst_fsw = ((float)delta_sw / (6.0f * dt));
    inv->switching_freq_hz = 0.98f * inv->switching_freq_hz + 0.02f * inst_fsw;

    /* 2. 计算开关损耗（电压电流交叠线性近似）：
     *    每次换相能耗 E_sw = 0.5 * V_dc * |I_phase| * (t_rise + t_fall)，除以 dt 得功率。 */
    float e_sw_total = 0.0f;
    float t_comm = (VSI_RISE_TIME_NS + VSI_FALL_TIME_NS);
    if (inv->current_state.sa != next_state.sa) e_sw_total += 0.5f * inv->v_dc * fabsf(i_a) * t_comm;
    if (inv->current_state.sb != next_state.sb) e_sw_total += 0.5f * inv->v_dc * fabsf(i_b) * t_comm;
    if (inv->current_state.sc != next_state.sc) e_sw_total += 0.5f * inv->v_dc * fabsf(i_c) * t_comm;
    inv->p_switching = e_sw_total / dt;

    /* 3. 计算 MOSFET 导通损耗：每相任意时刻总有 1 管导通，P_cond = (ia^2 + ib^2 + ic^2) * R_ds_on */
    inv->p_conduction = (i_a * i_a + i_b * i_b + i_c * i_c) * VSI_RDS_ON;
    inv->p_total_loss = inv->p_conduction + inv->p_switching;

    /* 4. 锁存新开关状态并刷新逆变器相电压、alpha-beta 电压与共模电压 */
    inv->current_state = next_state;
    inverter_get_voltages(&inv->current_state, inv->v_dc,
                          &inv->v_alpha, &inv->v_beta,
                          &inv->v_a_neutral, &inv->v_b_neutral, &inv->v_c_neutral,
                          &inv->common_mode_voltage);

    /* 5. 基于滑动平均功率计算效率（避免零矢量拍瞬时输出功率为 0 引起效率剧烈跳变）：
     *    - 电动模式 (p_out_avg >  0.1 W): eta = P_out / (P_out + P_loss)
     *    - 发电模式 (p_out_avg < -0.1 W): eta = (|P_out| - P_loss) / |P_out|
     *    - 空载待机 (|p_out_avg| <= 0.1 W): 置 0% */
    float p_out = inv->v_a_neutral * i_a + inv->v_b_neutral * i_b + inv->v_c_neutral * i_c;
    inv->p_out_avg = 0.98f * inv->p_out_avg + 0.02f * p_out;
    inv->p_loss_avg = 0.98f * inv->p_loss_avg + 0.02f * inv->p_total_loss;

    if (inv->p_out_avg > 0.1f) {
        inv->efficiency = (inv->p_out_avg / (inv->p_out_avg + inv->p_loss_avg)) * 100.0f;
    } else if (inv->p_out_avg < -0.1f) {
        float p_in_mech = -inv->p_out_avg;
        float p_regen = p_in_mech - inv->p_loss_avg;
        inv->efficiency = (p_regen > 0.0f) ? (p_regen / p_in_mech) * 100.0f : 0.0f;
    } else {
        inv->efficiency = 0.0f;
    }
    if (inv->efficiency > 100.0f) inv->efficiency = 100.0f;
    if (inv->efficiency < 0.0f) inv->efficiency = 0.0f;
}

/* =========================================================================
 * 3. 外环速度 PI 控制器（带 100 Hz 滤波与条件积分抗饱和）
 * ========================================================================= */

/** 速度外环 PI 状态结构体 */
typedef struct {
    float kp;                 /* 比例增益 Kp (A / RPM) */
    float ki;                 /* 积分增益 Ki (A / (RPM*s)) */
    float integrator;         /* 积分累加状态 (A) */
    float out_max;            /* 正向最大 q 轴电流限幅 (A) */
    float out_min;            /* 负向最大 q 轴电流限幅 (A) */
    float filtered_speed_rpm; /* 一阶低通滤波后的转速反馈 (RPM) */
} SpeedController_t;

/** 初始化速度环 PI 为默认增益与限幅 */
static void speed_controller_init(SpeedController_t* sc) {
    sc->kp = SPEED_KP;
    sc->ki = SPEED_KI;
    sc->integrator = 0.0f;
    sc->out_max = SPEED_MAX_TORQUE_CURRENT;
    sc->out_min = -SPEED_MAX_TORQUE_CURRENT;
    sc->filtered_speed_rpm = 0.0f;
}

/** 复位速度环内部积分器与滤波状态（保留增益设定） */
static void speed_controller_reset(SpeedController_t* sc) {
    sc->integrator = 0.0f;
    sc->filtered_speed_rpm = 0.0f;
}

/**
 * @brief 执行一次速度外环 PI 更新（每 1 ms 调用一次），返回 q 轴参考电流 i_q* (A)。
 */
static float speed_controller_step(SpeedController_t* sc, float speed_ref_rpm,
                                   float speed_feedback_rpm, float dt) {
    if (dt <= 0.0f) return 0.0f;

    /* 1. 转速反馈一阶低通滤波（截止频率 fc = 100 Hz，后向欧拉离散）：
     *    tau = 1 / (2*pi*100) ≈ 1.59 ms，alpha = tau / (tau + dt) */
    const float tau = 1.0f / (TWO_PI * 100.0f);
    float alpha = tau / (tau + dt);
    sc->filtered_speed_rpm = alpha * sc->filtered_speed_rpm + (1.0f - alpha) * speed_feedback_rpm;

    /* 2. 计算转速误差与比例/积分项 */
    float error = speed_ref_rpm - sc->filtered_speed_rpm;
    float p_term = sc->kp * error;
    float next_integrator = sc->integrator + (sc->ki * error * dt);
    float output = p_term + next_integrator;

    /* 3. 输出限幅 + 标准条件积分抗饱和（与 FOC PID_Speed 的 Clamping 保持完全一致） */
    if (output > sc->out_max) {
        output = sc->out_max;
        if (error < 0.0f) sc->integrator = next_integrator;
    } else if (output < sc->out_min) {
        output = sc->out_min;
        if (error > 0.0f) sc->integrator = next_integrator;
    } else {
        sc->integrator = next_integrator;
    }
    return output;
}

/* =========================================================================
 * 4. 内环 FCS-MPC 核心算法（1 拍延迟补偿 + 8 矢量两步预测寻优）
 * ========================================================================= */

/** FCS-MPC 内环完整运行状态结构体 */
typedef struct {
    float i_a, i_b, i_c;                /* 时刻 k 实测三相电流 (A) */
    float i_alpha, i_beta;              /* 静止两相电流 (A) */
    float i_d, i_q;                     /* 旋转 dq 实测电流 (A) */
    float theta_e, omega_e, v_dc;       /* 电角度 (rad)、电角速度 (rad/s)、母线电压 (V) */
    float i_d_ref, i_q_ref;             /* dq 参考电流指令 (A) */
    float i_d_k1, i_q_k1, theta_e_k1;   /* 1 拍延迟补偿推算出的 k+1 时刻状态 */
    InverterSwitchState_t opt_state_k;  /* 本拍 [k, k+1] 正在实际施加的开关矢量 */
    InverterSwitchState_t opt_state_k1; /* 本拍寻优得到的、留待下一拍 [k+1, k+2] 施加的矢量 */
    uint8_t applied_vector_idx;         /* 本拍实际施加的矢量编号 (0..7) */
    uint8_t opt_vector_idx;             /* 下一拍待施加的最优矢量编号 (0..7) */
    float lambda_d, lambda_q;           /* dq 电流跟踪权重 */
    float lambda_sw, lambda_cmv;        /* 开关次数惩罚权重、共模电压抑制权重 */
    float min_cost;                     /* 本拍寻优得到的最小代价值 J_opt */
    bool overcurrent_tripped;           /* 实测电流幅值超限标志 */
    uint32_t execution_cycles;          /* 累计执行控制拍数 */
} FCS_MPC_t;

/** 将电角度规约到 [-pi, pi]，防止长时间旋转后三角函数输入过大导致精度损失 */
static inline float wrap_angle(float angle) {
    while (angle > (float)M_PI)  angle -= TWO_PI;
    while (angle < -(float)M_PI) angle += TWO_PI;
    return angle;
}

/** 幅值不变 Clarke 变换：(a, b, c) -> (alpha, beta) */
static void clarke_transform(float a, float b, float c, float* alpha, float* beta) {
    *alpha = TWO_THIRDS * (a - 0.5f * b - 0.5f * c);
    *beta  = TWO_THIRDS * (0.8660254038f * (b - c));
}

/** 正向 Park 变换：(alpha, beta) -> 同步旋转坐标系 (d, q) */
static void park_transform(float alpha, float beta, float sin_th, float cos_th, float* d, float* q) {
    *d =  alpha * cos_th + beta * sin_th;
    *q = -alpha * sin_th + beta * cos_th;
}

/** 复位 MPC 动态状态至初始零矢量 V0，同时保留当前多目标权重 */
static void mpc_reset(FCS_MPC_t* mpc) {
    float ld = mpc->lambda_d, lq = mpc->lambda_q, lsw = mpc->lambda_sw, lcmv = mpc->lambda_cmv;
    memset(mpc, 0, sizeof(*mpc));
    mpc->v_dc = VSI_VBUS_NOMINAL;
    mpc->opt_state_k = INVERTER_VECTORS[0];
    mpc->opt_state_k1 = INVERTER_VECTORS[0];
    mpc->lambda_d = ld;
    mpc->lambda_q = lq;
    mpc->lambda_sw = lsw;
    mpc->lambda_cmv = lcmv;
}

/** 初始化 MPC 结构体并加载默认多目标代价权重 */
static void mpc_init(FCS_MPC_t* mpc) {
    memset(mpc, 0, sizeof(*mpc));
    mpc->lambda_d = MPC_WEIGHT_ID;
    mpc->lambda_q = MPC_WEIGHT_IQ;
    mpc->lambda_sw = MPC_WEIGHT_SW;
    mpc->lambda_cmv = MPC_WEIGHT_CMV;
    mpc_reset(mpc);
}

/**
 * @brief 执行一拍 FCS-MPC 核心控制算法（每 50 us / 20 kHz 调用一次）。
 *
 * 【1 拍延迟补偿管线说明】
 * 实际数字控制器从采样到输出 PWM 存在 1 个控制周期的计算延时：
 *   - 阶段 0：将上一拍选好的 opt_state_k1 推进为本拍 [k, k+1] 实际施加的 opt_state_k；
 *   - 阶段 1：对时刻 k 的三相实测电流做 Clarke + Park 变换得到 (i_d, i_q)；
 *   - 阶段 2：用正在施加的 opt_state_k 前向欧拉预测 k+1 时刻电流 (i_d_k1, i_q_k1) 与电角度；
 *   - 阶段 3：以 k+1 为起点，穷举 8 个候选矢量预测 k+2 时刻电流，计算 4 项多目标代价并择优；
 *   - 阶段 4：将最优候选锁存到 opt_state_k1，留待下一拍施加。
 */
static float g_ts_ctrl = MPC_TS;         /* 当前内环采样周期 (s)，由 mdlStart 从 PARAM_TS 读取 */

static void mpc_step(FCS_MPC_t* mpc,
                     float i_a, float i_b, float i_c,
                     float theta_e, float omega_e,
                     float i_d_ref, float i_q_ref,
                     float v_dc) {
    mpc->execution_cycles++;
    mpc->i_a = i_a;
    mpc->i_b = i_b;
    mpc->i_c = i_c;
    mpc->theta_e = wrap_angle(theta_e);
    mpc->omega_e = omega_e;
    mpc->i_d_ref = i_d_ref;
    mpc->i_q_ref = i_q_ref;
    mpc->v_dc = (v_dc > 1.0f && isfinite(v_dc)) ? v_dc : VSI_VBUS_NOMINAL;

    /* 阶段 0：1 拍延迟管线推进（上一拍选出的最优矢量成为本拍实际输出矢量） */
    mpc->opt_state_k = mpc->opt_state_k1;
    mpc->applied_vector_idx = mpc->opt_vector_idx;

    /* 阶段 1：实测电流坐标变换（abc -> alpha-beta -> dq）及过流标志更新 */
    clarke_transform(i_a, i_b, i_c, &mpc->i_alpha, &mpc->i_beta);
    float sin_th = sinf(mpc->theta_e);
    float cos_th = cosf(mpc->theta_e);
    park_transform(mpc->i_alpha, mpc->i_beta, sin_th, cos_th, &mpc->i_d, &mpc->i_q);

    float i_meas_sq = mpc->i_d * mpc->i_d + mpc->i_q * mpc->i_q;
    mpc->overcurrent_tripped = (i_meas_sq > (MOTOR_PEAK_CURRENT * MOTOR_PEAK_CURRENT));

    /* 阶段 2：1 拍延迟补偿预测 (k -> k+1)
     * 连续 PMSM 同步坐标系方程前向欧拉离散化（dt = Ts = 50 us）：
     *   i_d(k+1) = (1 - Rs*dt/Ld)*i_d(k) + (Lq*dt/Ld)*omega_e*i_q(k) + (dt/Ld)*v_d(k)
     *   i_q(k+1) = (1 - Rs*dt/Lq)*i_q(k) - (Ld*dt/Lq)*omega_e*i_d(k) - (psi*dt/Lq)*omega_e + (dt/Lq)*v_q(k) */
    float v_alpha_k, v_beta_k, v_d_k, v_q_k;
    inverter_get_voltages(&mpc->opt_state_k, mpc->v_dc, &v_alpha_k, &v_beta_k, NULL, NULL, NULL, NULL);
    park_transform(v_alpha_k, v_beta_k, sin_th, cos_th, &v_d_k, &v_q_k);

    const float dt  = g_ts_ctrl;
    const float Ld  = MOTOR_LD;
    const float Lq  = MOTOR_LQ;
    const float Rs  = MOTOR_RS;
    const float psi = MOTOR_FLUX;

    mpc->i_d_k1 = (1.0f - (Rs * dt / Ld)) * mpc->i_d + ((Lq * dt / Ld) * omega_e * mpc->i_q) + ((dt / Ld) * v_d_k);
    mpc->i_q_k1 = (1.0f - (Rs * dt / Lq)) * mpc->i_q - ((Ld * dt / Lq) * omega_e * mpc->i_d) - ((psi * dt / Lq) * omega_e) + ((dt / Lq) * v_q_k);
    /* 单拍 50 us 内电角速度近似恒定，线性外推 k+1 时刻电角度 */
    mpc->theta_e_k1 = wrap_angle(mpc->theta_e + omega_e * dt);

    /* 预计算 k+1 时刻三角函数，供下面 8 个候选矢量循环复用 */
    float sin_th_k1 = sinf(mpc->theta_e_k1);
    float cos_th_k1 = cosf(mpc->theta_e_k1);

    /* 阶段 3：穷举 8 个离散候选矢量 (k+1 -> k+2)，计算多目标代价并选出最优矢量 */
    float min_cost = FLT_MAX;
    uint8_t best_idx = 0;

    for (uint8_t j = 0; j < 8; j++) {
        InverterSwitchState_t cand = INVERTER_VECTORS[j];
        float v_alpha_j, v_beta_j, v_cm_j, v_d_j, v_q_j;
        inverter_get_voltages(&cand, mpc->v_dc, &v_alpha_j, &v_beta_j, NULL, NULL, NULL, &v_cm_j);
        park_transform(v_alpha_j, v_beta_j, sin_th_k1, cos_th_k1, &v_d_j, &v_q_j);

        /* 预测施加候选矢量 cand 后 k+2 时刻的 d-q 电流 */
        float pred_id = (1.0f - (Rs * dt / Ld)) * mpc->i_d_k1 + ((Lq * dt / Ld) * omega_e * mpc->i_q_k1) + ((dt / Ld) * v_d_j);
        float pred_iq = (1.0f - (Rs * dt / Lq)) * mpc->i_q_k1 - ((Ld * dt / Lq) * omega_e * mpc->i_d_k1) - ((psi * dt / Lq) * omega_e) + ((dt / Lq) * v_q_j);

        /* 代价项 1：dq 电流跟踪误差平方和（核心控制目标） */
        float err_d = i_d_ref - pred_id;
        float err_q = i_q_ref - pred_iq;
        float j_tracking = mpc->lambda_d * (err_d * err_d) + mpc->lambda_q * (err_q * err_q);

        /* 代价项 2：桥臂换相次数惩罚（降低平均开关频率与开关损耗） */
        uint8_t delta_sw = inverter_commutation_distance(mpc->opt_state_k, cand);
        float j_sw = mpc->lambda_sw * (float)delta_sw;

        /* 代价项 3：归一化共模电压平方惩罚（减轻电机轴承共模电流应力） */
        float normalized_cmv = fabsf(v_cm_j) / mpc->v_dc;
        float j_cmv = mpc->lambda_cmv * (normalized_cmv * normalized_cmv);

        /* 代价项 4：过流硬势垒约束（若预测电流幅值超限则施加极大罚值） */
        float i_mag_sq = pred_id * pred_id + pred_iq * pred_iq;
        float j_penalty = 0.0f;
        if (i_mag_sq > (MOTOR_PEAK_CURRENT * MOTOR_PEAK_CURRENT)) {
            j_penalty = MPC_WEIGHT_OVERCURRENT * (i_mag_sq - (MOTOR_PEAK_CURRENT * MOTOR_PEAK_CURRENT));
        }

        /* 汇总总代价并记录全局最优矢量 */
        float total_cost = j_tracking + j_sw + j_cmv + j_penalty;
        if (total_cost < min_cost) {
            min_cost = total_cost;
            best_idx = j;
        }
    }

    /* 阶段 4：锁存最优候选为下一拍待施加矢量 */
    mpc->min_cost = min_cost;
    mpc->opt_vector_idx = best_idx;
    mpc->opt_state_k1 = INVERTER_VECTORS[best_idx];
}

/* =========================================================================
 * 5. 系统级步进封装（外环 1 kHz + 内环 20 kHz 双闭环调度与遥测输出）
 * ========================================================================= */

/** 单拍输出给 Simulink 端口的 14 路遥测缓存结构体 */
typedef struct {
    float i_d, i_q, i_d_ref, i_q_ref, torque_elec;
    uint8_t sa, sb, sc, opt_vector;
    float v_cm, p_total_loss, efficiency, switching_freq_hz, min_cost;
} MPCTelemetry_t;

/* 文件级静态单例实例（面向单电机仿真，由 mdlStart 初始化、mdlTerminate 复位） */
static FCS_MPC_t g_mpc;
static Inverter2LVSI_t g_inverter;
static SpeedController_t g_speed_ctrl;
static float g_iq_ref = 0.0f;            /* 锁存的 q 轴转矩电流参考值（20 拍保持） */
static uint32_t g_speed_tick_counter = 0;/* 速度环 20:1 降采样计数器（0..19 循环） */
static MPCTelemetry_t g_last_telem;      /* 最近一拍控制输出缓存 */

static uint32_t g_speed_div = 20;        /* 速度外环降采样比 (SPEED_LOOP_TS / g_ts_ctrl) */

/** 执行一拍完整双闭环控制并刷新遥测输出 */
static void mpc_system_step(float i_a, float i_b, float i_c,
                            float theta_e, float omega_m_rpm,
                            float speed_ref_rpm, float v_dc,
                            MPCTelemetry_t* out) {
    /* 1. 外环速度 PI 降采样调度：保持 1 ms (1 kHz) 更新一次 q 轴电流参考 */
    if (g_speed_tick_counter == 0) {
        g_iq_ref = speed_controller_step(&g_speed_ctrl, speed_ref_rpm, omega_m_rpm, SPEED_LOOP_TS);
    }
    if (++g_speed_tick_counter >= g_speed_div) {
        g_speed_tick_counter = 0;
    }

    /* 2. 机械转速 (RPM) -> 电角速度 omega_e (rad/s) */
    float omega_e = (omega_m_rpm * (TWO_PI / 60.0f)) * (float)MOTOR_POLE_PAIRS;

    /* 3. 内环 FCS-MPC 寻优（表贴式电机 MTPA 策略：i_d* = 0） */
    float id_ref = 0.0f;
    mpc_step(&g_mpc, i_a, i_b, i_c, theta_e, omega_e, id_ref, g_iq_ref, v_dc);

    /* 4. 同步实时母线电压并在逆变器遥测模型上施加本拍矢量 opt_state_k */
    inverter_set_vdc(&g_inverter, g_mpc.v_dc);
    inverter_apply_state(&g_inverter, g_mpc.opt_state_k, i_a, i_b, i_c, g_ts_ctrl);

    /* 5. 打包 14 路输出遥测信号 */
    out->sa                = g_inverter.current_state.sa;
    out->sb                = g_inverter.current_state.sb;
    out->sc                = g_inverter.current_state.sc;
    out->opt_vector        = g_mpc.applied_vector_idx;
    out->i_d               = g_mpc.i_d;
    out->i_q               = g_mpc.i_q;
    out->i_d_ref           = id_ref;
    out->i_q_ref           = g_iq_ref;
    out->torque_elec       = 1.5f * (float)MOTOR_POLE_PAIRS * MOTOR_FLUX * g_mpc.i_q;
    out->v_cm              = g_inverter.common_mode_voltage;
    out->p_total_loss      = g_inverter.p_total_loss;
    out->efficiency        = g_inverter.efficiency;
    out->switching_freq_hz = g_inverter.switching_freq_hz;
    out->min_cost          = g_mpc.min_cost;
}

/* =========================================================================
 * 6. Simulink Level-2 C-MEX S-Function 标准回调实现
 * ========================================================================= */
#define NUM_PARAMS    2
#define PARAM_TS(S)   ssGetSFcnParam(S, 0) /* 参数 0：采样周期 Ts */
#define PARAM_CTRL(S) ssGetSFcnParam(S, 1) /* 参数 1：7 维控制参数向量 */

/** 声明 S-Function 的参数个数、状态数、输入/输出端口宽度与采样时间个数 */
static void mdlInitializeSizes(SimStruct *S) {
    ssSetNumSFcnParams(S, NUM_PARAMS);
    if (ssGetNumSFcnParams(S) != ssGetSFcnParamsCount(S)) return;

    /* 纯离散外部算法（状态由内部 C 静态结构体维护，无需 Simulink 分配连续/离散状态） */
    ssSetNumContStates(S, 0);
    ssSetNumDiscStates(S, 0);

    /* 输入端口 0：宽度 7，直接馈通（mdlOutputs 直接依赖当前输入 u），内存连续 */
    if (!ssSetNumInputPorts(S, 1)) return;
    ssSetInputPortWidth(S, 0, 7);
    ssSetInputPortDirectFeedThrough(S, 0, 1);
    ssSetInputPortRequiredContiguous(S, 0, 1);

    /* 输出端口 0：宽度 14 */
    if (!ssSetNumOutputPorts(S, 1)) return;
    ssSetOutputPortWidth(S, 0, 14);

    ssSetNumSampleTimes(S, 1);
    ssSetNumRWork(S, 0);
    ssSetNumIWork(S, 0);
    ssSetNumPWork(S, 0);
    ssSetNumModes(S, 0);
    ssSetNumNonsampledZCs(S, 0);

    ssSetOptions(S, SS_OPTION_EXCEPTION_FREE_CODE);
}

/** 配置离散采样周期 Ts（由模块参数 0 传入，默认 50 us） */
static void mdlInitializeSampleTimes(SimStruct *S) {
    real_T Ts = mxGetScalar(PARAM_TS(S));
    ssSetSampleTime(S, 0, Ts);
    ssSetOffsetTime(S, 0, 0.0);
}

/** 仿真启动时调用一次：重置控制器/逆变器/速度环，并用模块参数覆盖权重与 PI 增益 */
#define MDL_START
static void mdlStart(SimStruct *S) {
    memset(&g_last_telem, 0, sizeof(g_last_telem));
    mpc_init(&g_mpc);
    inverter_init(&g_inverter, VSI_VBUS_NOMINAL);
    speed_controller_init(&g_speed_ctrl);
    g_iq_ref = 0.0f;
    g_speed_tick_counter = 0;

    real_T ts_in = mxGetScalar(PARAM_TS(S));
    g_ts_ctrl = (ts_in > 1e-7) ? (float)ts_in : MPC_TS;
    uint32_t div = (uint32_t)(SPEED_LOOP_TS / g_ts_ctrl + 0.5f);
    g_speed_div = (div >= 1) ? div : 1;

    if (mxGetNumberOfElements(PARAM_CTRL(S)) >= 7) {
        const real_T *pCtrl = mxGetPr(PARAM_CTRL(S));
        g_mpc.lambda_d   = (float)pCtrl[0];
        g_mpc.lambda_q   = (float)pCtrl[1];
        g_mpc.lambda_sw  = (float)pCtrl[2];
        g_mpc.lambda_cmv = (float)pCtrl[3];
        g_speed_ctrl.kp  = (float)pCtrl[4];
        g_speed_ctrl.ki  = (float)pCtrl[5];
        if (pCtrl[6] > 0.0) {
            g_speed_ctrl.out_max =  (float)pCtrl[6];
            g_speed_ctrl.out_min = -(float)pCtrl[6];
        }
    }
}

/** 每个仿真步调用：仅在主时间步且命中 20 kHz 采样点时推进控制算法，避免 ode4 中间子步重复更新状态 */
static void mdlOutputs(SimStruct *S, int_T tid) {
    const real_T *u = (const real_T*) ssGetInputPortSignal(S, 0);
    real_T       *y = (real_T*) ssGetOutputPortSignal(S, 0);

    if (ssIsMajorTimeStep(S) && ssIsSampleHit(S, 0, tid)) {
        mpc_system_step((float)u[0], (float)u[1], (float)u[2],
                        (float)u[3], (float)u[4], (float)u[5], (float)u[6],
                        &g_last_telem);
    }

    /* 将锁存的 14 路遥测输出写入 Simulink 输出端口 */
    y[0]  = (real_T)g_last_telem.sa;
    y[1]  = (real_T)g_last_telem.sb;
    y[2]  = (real_T)g_last_telem.sc;
    y[3]  = (real_T)g_last_telem.opt_vector;
    y[4]  = (real_T)g_last_telem.i_d;
    y[5]  = (real_T)g_last_telem.i_q;
    y[6]  = (real_T)g_last_telem.i_d_ref;
    y[7]  = (real_T)g_last_telem.i_q_ref;
    y[8]  = (real_T)g_last_telem.torque_elec;
    y[9]  = (real_T)g_last_telem.v_cm;
    y[10] = (real_T)g_last_telem.p_total_loss;
    y[11] = (real_T)g_last_telem.efficiency;
    y[12] = (real_T)g_last_telem.switching_freq_hz;
    y[13] = (real_T)g_last_telem.min_cost;
}

/** 仿真结束时复位内部静态状态，确保下次运行干净启动 */
static void mdlTerminate(SimStruct *S) {
    (void)S;
    mpc_reset(&g_mpc);
    inverter_init(&g_inverter, g_inverter.v_dc);
    speed_controller_reset(&g_speed_ctrl);
    g_iq_ref = 0.0f;
    g_speed_tick_counter = 0;
}

/* Simulink MEX S-Function 固定尾部入口 */
#ifdef MATLAB_MEX_FILE
#include "simulink.c"
#else
#include "cg_sfun.h"
#endif
