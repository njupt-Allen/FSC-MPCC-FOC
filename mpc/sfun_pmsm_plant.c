/*
 * =========================================================================
 * sfun_pmsm_plant.c  (详尽注释版)
 *
 * 三相表贴式永磁同步电机（SPMSM）连续状态空间 Level-2 C-MEX S-Function
 * 在 MATLAB 中直接执行 `mex sfun_pmsm_plant.c` 即可编译。
 *
 * 【数学模型概述】
 * 采用转子同步旋转 d-q 坐标系下的 4 阶连续非线性状态方程（由 Simulink ode4
 * 四阶龙格-库塔求解器以 10 us 步长积分）：
 *   状态向量 x = [i_d, i_q, omega_m, theta_e]^T
 *   1. 电气方程（表贴式 Ld = Lq = Ls）：
 *        d(i_d)/dt = (1/Ls) * (v_d - Rs*i_d + omega_e*Ls*i_q)
 *        d(i_q)/dt = (1/Ls) * (v_q - Rs*i_q - omega_e*Ls*i_d - omega_e*psi_f)
 *   2. 电磁转矩与机械运动方程（含 6 次谐波齿槽转矩扰动）：
 *        T_e          = 1.5 * P * psi_f * i_q
 *        T_cog        = Tcog_mag * sin(6 * theta_e)
 *        d(omega_m)/dt = (1/J) * (T_e - T_load - T_cog - B * omega_m)
 *   3. 电角度积分方程：
 *        d(theta_e)/dt = omega_e = P * omega_m
 *
 * 【Simulink 模块端口定义】
 * 参数 (2 个):
 *   Param 0: MotorParamVec = [Rs, Ls, psi_f, P, J, B, Vbus, In]
 *   Param 1: Tcog_mag      = 6 次谐波齿槽转矩幅值 (N*m)
 *
 * 输入 (Port 0, 宽度 5):
 *   u[0..2] : [Sa, Sb, Sc]  逆变器三相开关状态 {0, 1} 或等效占空比 (0..1)
 *   u[3]    : T_load        外部负载转矩 (N*m)
 *   u[4]    : V_bus         实时直流母线电压 (V)
 *
 * 输出 (Port 0, 宽度 9):
 *   y[0..2] : [i_a, i_b, i_c]  实际三相定子电流 (A)
 *   y[3]    : theta_e          规约到 [0, 2*pi) 的转子电角度 (rad)
 *   y[4]    : speed_rpm        转子机械转速 (RPM)
 *   y[5]    : omega_e          转子电角速度 (rad/s)
 *   y[6]    : T_e              瞬时电磁转矩 (N*m)
 *   y[7..8] : [i_d, i_q]       实际同步坐标系 d-q 电流 (A)
 * =========================================================================
 */

#define S_FUNCTION_NAME  sfun_pmsm_plant
#define S_FUNCTION_LEVEL 2

#include "simstruc.h"   /* Simulink S-Function 接口定义 */
#include <math.h>       /* sin / cos / fmod */

/* 兼容 Windows MSVC 编译器未默认定义 M_PI 的情况 */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define NUM_PARAMS      2
#define PARAM_MOTOR(S)  ssGetSFcnParam(S, 0) /* 参数 0：8 元素电机参数向量 */
#define PARAM_TCOG(S)   ssGetSFcnParam(S, 1) /* 参数 1：齿槽转矩幅值 */
#define NUM_CONT_STATES 4                    /* 4 个连续状态：[i_d, i_q, omega_m, theta_e] */

/** 声明参数、连续状态维度、输入输出端口宽度（输出仅依赖状态，非直接馈通，可天然打破闭环代数环） */
static void mdlInitializeSizes(SimStruct *S) {
    ssSetNumSFcnParams(S, NUM_PARAMS);
    if (ssGetNumSFcnParams(S) != ssGetSFcnParamsCount(S)) return;

    ssSetNumContStates(S, NUM_CONT_STATES);
    ssSetNumDiscStates(S, 0);

    /* 输入端口 0：宽度 5，DirectFeedThrough = 0（输出只与积分状态 x 有关，无代数环） */
    if (!ssSetNumInputPorts(S, 1)) return;
    ssSetInputPortWidth(S, 0, 5);
    ssSetInputPortDirectFeedThrough(S, 0, 0);
    ssSetInputPortRequiredContiguous(S, 0, 1);

    /* 输出端口 0：宽度 9 */
    if (!ssSetNumOutputPorts(S, 1)) return;
    ssSetOutputPortWidth(S, 0, 9);

    ssSetNumSampleTimes(S, 1);
    ssSetNumRWork(S, 0);
    ssSetNumIWork(S, 0);
    ssSetNumPWork(S, 0);
    ssSetNumModes(S, 0);
    ssSetNumNonsampledZCs(S, 0);

    ssSetOptions(S, SS_OPTION_EXCEPTION_FREE_CODE);
}

/** 设置为连续采样时间（由顶层固定步长 ode4 求解器驱动） */
static void mdlInitializeSampleTimes(SimStruct *S) {
    ssSetSampleTime(S, 0, CONTINUOUS_SAMPLE_TIME);
    ssSetOffsetTime(S, 0, 0.0);
}

/** 初始化 4 个连续状态：电机从静止、零电流、零电角度启动 */
#define MDL_INITIALIZE_CONDITIONS
static void mdlInitializeConditions(SimStruct *S) {
    real_T *x = ssGetContStates(S);
    x[0] = 0.0; /* i_d     = 0 A */
    x[1] = 0.0; /* i_q     = 0 A */
    x[2] = 0.0; /* omega_m = 0 rad/s */
    x[3] = 0.0; /* theta_e = 0 rad */
}

/** 输出方程：由连续状态 x 计算三相电流、电角度、转速、电角速度、转矩及 dq 电流 */
static void mdlOutputs(SimStruct *S, int_T tid) {
    real_T *x = ssGetContStates(S);
    real_T *y = ssGetOutputPortRealSignal(S, 0);

    /* 读取永磁体磁链 psi_f 与极对数 P */
    const real_T *pMotor = mxGetPr(PARAM_MOTOR(S));
    real_T psi_f = pMotor[2];
    int_T  P     = (int_T)pMotor[3];

    real_T id      = x[0];
    real_T iq      = x[1];
    real_T omega_m = x[2];
    real_T theta_e = x[3];

    /* 1. 将电角度规约到 [0, 2*pi) 供角度传感输出 */
    real_T theta_norm = fmod(theta_e, 2.0 * M_PI);
    if (theta_norm < 0.0) theta_norm += 2.0 * M_PI;

    /* 2. 逆 Park 变换：(i_d, i_q) -> 静止两相 (i_alpha, i_beta) */
    real_T cos_th  = cos(theta_norm);
    real_T sin_th  = sin(theta_norm);
    real_T i_alpha = id * cos_th - iq * sin_th;
    real_T i_beta  = id * sin_th + iq * cos_th;

    /* 3. 逆 Clarke 变换（幅值不变）：(i_alpha, i_beta) -> 三相电流 (i_a, i_b, i_c) */
    y[0] = i_alpha;
    y[1] = -0.5 * i_alpha + 0.8660254037844386 * i_beta;
    y[2] = -0.5 * i_alpha - 0.8660254037844386 * i_beta;

    /* 4. 运动学与转矩输出 */
    y[3] = theta_norm;                       /* 电角度 (rad) */
    y[4] = omega_m * (60.0 / (2.0 * M_PI));  /* 机械转速 (RPM) */
    y[5] = (real_T)P * omega_m;              /* 电角速度 omega_e (rad/s) */
    y[6] = 1.5 * (real_T)P * psi_f * iq;     /* 电磁转矩 T_e (N*m) */

    /* 5. d-q 轴真实电流输出 */
    y[7] = id;
    y[8] = iq;

    (void)tid;
}

/** 状态导数方程：由逆变器开关状态、负载转矩和母线电压计算 dx/dt */
#define MDL_DERIVATIVES
static void mdlDerivatives(SimStruct *S) {
    real_T *x  = ssGetContStates(S);
    real_T *dx = ssGetdX(S);
    const real_T *u = (const real_T*) ssGetInputPortRealSignal(S, 0);

    /* 解析电机物理参数与齿槽转矩幅值 */
    const real_T *pMotor = mxGetPr(PARAM_MOTOR(S));
    real_T Rs       = pMotor[0]; /* 定子相电阻 (Ohm) */
    real_T Ls       = pMotor[1]; /* 定子电感 Ld = Lq (H) */
    real_T psi_f    = pMotor[2]; /* 永磁体磁链 (Wb) */
    int_T  P        = (int_T)pMotor[3]; /* 极对数 */
    real_T J        = pMotor[4]; /* 转动惯量 (kg*m^2) */
    real_T B        = pMotor[5]; /* 粘性阻尼系数 (N*m*s/rad) */
    real_T Tcog_mag = mxGetScalar(PARAM_TCOG(S));

    real_T Tload = u[3]; /* 外部负载转矩 (N*m) */
    real_T Vbus  = u[4]; /* 直流母线电压 (V) */

    real_T id      = x[0];
    real_T iq      = x[1];
    real_T omega_m = x[2];
    real_T theta_e = x[3];

    /* 1. 逆变器桥臂中点相对虚拟母线中点 (Vbus/2) 的极点电压 */
    real_T va = (u[0] - 0.5) * Vbus;
    real_T vb = (u[1] - 0.5) * Vbus;
    real_T vc = (u[2] - 0.5) * Vbus;

    /* 2. 幅值不变 Clarke 变换（自动抵消三相共模零序分量）：(va, vb, vc) -> (v_alpha, v_beta) */
    real_T v_alpha = (2.0 / 3.0) * (va - 0.5 * vb - 0.5 * vc);
    real_T v_beta  = (1.0 / 1.732050807568877) * (vb - vc);

    /* 3. 正向 Park 变换：(v_alpha, v_beta) -> 同步旋转坐标系电压 (vd, vq) */
    real_T cos_th = cos(theta_e);
    real_T sin_th = sin(theta_e);
    real_T vd =  v_alpha * cos_th + v_beta * sin_th;
    real_T vq = -v_alpha * sin_th + v_beta * cos_th;

    real_T omega_e = (real_T)P * omega_m;

    /* 4. 定子 d-q 轴电流微分方程（含交叉耦合电动势与反电动势项） */
    dx[0] = (1.0 / Ls) * (vd - Rs * id + omega_e * Ls * iq);
    dx[1] = (1.0 / Ls) * (vq - Rs * iq - omega_e * Ls * id - omega_e * psi_f);

    /* 5. 转子机械运动方程（含 6 次电角度谐波齿槽转矩与粘性摩擦阻尼） */
    real_T Te   = 1.5 * (real_T)P * psi_f * iq;
    real_T Tcog = Tcog_mag * sin(6.0 * theta_e);
    dx[2] = (1.0 / J) * (Te - Tload - Tcog - B * omega_m);

    /* 6. 电角度微分方程 */
    dx[3] = omega_e;
}

/** 仿真结束清理回调（本模块无动态内存分配，空实现） */
static void mdlTerminate(SimStruct *S) {
    (void)S;
}

/* Simulink MEX S-Function 固定尾部入口 */
#ifdef MATLAB_MEX_FILE
#include "simulink.c"
#else
#include "cg_sfun.h"
#endif
