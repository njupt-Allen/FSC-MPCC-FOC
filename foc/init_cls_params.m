% =========================================================================
% init_cls_params.m
% 初始化 CLS.slx (FOC: PI + SVPWM) 所需的统一电机参数、工况与控制器参数
% 与 E:\motor\motor_simulink_simple\run_mpc_sim.m 中的 SPMSM 参数完全一致
%
% 用法：
%   init_cls_params          % 若 Base Workspace 尚未定义则加载默认参数
%   init_cls_params('force') % 强制覆盖 Base Workspace 中的参数
% =========================================================================
function init_cls_params(mode)
    force = (nargin >= 1) && strcmpi(mode, 'force');

    if force || ~evalin('base', 'exist(''pmsm'', ''var'')')
        % --- 1. 统一永磁同步电机参数 (100 W 表贴式 SPMSM) ---
        pmsm.Rs    = 0.50;      % 定子电阻 (Ohm)
        pmsm.Ls    = 1.0e-3;    % 定子电感 Ld = Lq (H)
        pmsm.psi_f = 0.015;     % 永磁体磁链 (Wb)
        pmsm.P     = 4;         % 极对数
        pmsm.J     = 0.000080;  % 转动惯量 (kg*m^2)
        pmsm.B     = 0.00010;   % 粘性阻尼系数 (N*m*s/rad)
        pmsm.Vbus  = 24.0;      % 标称母线电压 (V)
        pmsm.Imax  = 12.0;      % 峰值电流上限 (A)
        pmsm.Tcog  = 0.005;     % 6 次谐波齿槽转矩幅值 (N*m)
        assignin('base', 'pmsm', pmsm);
    else
        pmsm = evalin('base', 'pmsm');
    end

    % 兼容 CLS.slx 内部已有 Gain / Gain_we 对 Pn 的引用
    assignin('base', 'Pn', pmsm.P);

    if force || ~evalin('base', 'exist(''cfg'', ''var'')')
        % --- 2. 统一测试工况配置（三段工况） ---
        cfg.Ts_ctrl = 5.0e-5;   % 20 kHz 参考控制周期
        cfg.Ts_sim  = 1.0e-5;   % 统一数据记录步长 (10 us)
        cfg.T_end   = 2.0;      % 仿真总时长 (s)
        cfg.w_ref   = 1800.0;   % 目标稳态转速 (RPM)
        cfg.t_ramp  = 0.15;     % 软启动斜坡时长 (s)
        cfg.t_load  = 0.8;      % 突加负载时刻 (s)
        cfg.T_load  = 0.10;     % 负载转矩幅值 (N*m)
        cfg.v_dc    = 24.0;     % 标称母线电压 (V)
        cfg.t_sag   = 1.3;      % 母线跌落开始时刻 (s)
        cfg.v_sag   = 6.0;      % 母线跌落深度 (24V -> 18V)
        cfg.d_sag   = 0.3;      % 母线跌落持续时间 (s)
        assignin('base', 'cfg', cfg);
    else
        cfg = evalin('base', 'cfg');
    end

    if force || ~evalin('base', 'exist(''foc'', ''var'')')
        % --- 3. FOC (PI + SVPWM) 控制器参数 ---
        foc.f_pwm    = 10000.0;                 % SVPWM 开关频率 (10 kHz)
        foc.Ts_curr  = 1.0 / foc.f_pwm;         % 电流环离散采样周期 (100 us)
        foc.Ts_spd   = 1.0e-3;                  % 速度外环离散周期 (1 kHz, 与 FCS-MPC 一致)
        foc.Ts_power = 5.0e-6;                  % Simscape powergui 离散步长 (5 us, 10kHz 载波下每周期 20 步)

        % 外环速度 PI：换算自 FCS-MPC (kp=0.045 A/RPM, ki=0.80 A/(RPM*s))
        % CLS.slx 速度误差单位为 rad/s，故乘以 30/pi
        foc.spd_kp   = 0.045 * (30.0 / pi);     % ~0.4297 A/(rad/s)
        foc.spd_ki   = 0.80  * (30.0 / pi);     % ~7.6394 A/(rad/s*s)
        foc.iq_max   = 8.0;                     % q 轴电流限幅 (A, 与 FCS-MPC 一致)
        foc.spd_lpf_fc    = 100.0;              % 测速一阶低通截止频率 (100 Hz, 与 FCS-MPC 一致)
        tau_spd           = 1.0 / (2.0 * pi * foc.spd_lpf_fc);
        foc.spd_lpf_alpha = tau_spd / (tau_spd + foc.Ts_spd); % 后向欧拉离散系数 alpha

        % 内环电流 PI：零极点对消法 (带宽 fc = 800 Hz -> wc = 2*pi*800)
        foc.wc       = 2.0 * pi * 800.0;        % 电流环目标带宽 (rad/s)
        foc.curr_kp  = foc.wc * pmsm.Ls;        % ~5.0265 V/A
        foc.curr_ki  = foc.wc * pmsm.Rs;        % ~2513.3 V/(A*s)
        foc.v_max    = cfg.v_dc / sqrt(3.0);    % SVPWM 线性调制电压限幅 (~13.86 V)

        assignin('base', 'foc', foc);
    end
end
