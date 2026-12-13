% =========================================================================
% run_mpc_sim.m  (简洁变量 + 零交叉分区域布线版)
%
% FCS-MPC 永磁同步电机 Simulink 仿真总控脚本
% 集成：参数初始化 + 按需编译 MEX + 自动构建模型 + 仿真运行 + 指标统计 +
%       总览绘图 + 示波器波形自动导出到 result/ 文件夹。
%
% 用法：
%   run_mpc_sim                % 运行仿真、绘图，并保存 3 个示波器图片至 result/
%   run_mpc_sim('init')        % 仅将参数加载到 Base Workspace（PreLoadFcn/InitFcn 自动调用）
%   run_mpc_sim('save_scopes') % 按示波器分别保存波形图片（StopFcn 自动调用）
%   run_mpc_sim('compile')     % 强制重新编译两个单文件 C-MEX S-Function
%   run_mpc_sim('model')       % 仅重建 pmsm_mpc_simulink.slx
%   run_mpc_sim('rebuild')     % 强制重新编译 MEX 并重建 pmsm_mpc_simulink.slx
% =========================================================================

function run_mpc_sim(action)
    if nargin < 1
        action = 'run';
    end

    here = fileparts(mfilename('fullpath'));
    addpath(here);
    mdl = 'pmsm_mpc_simulink';
    slx_path = fullfile(here, [mdl, '.slx']);

    % 1. 加载简洁命名的参数结构体到 Base Workspace
    [pmsm, mpc, cfg, fault] = load_params_to_base(); %#ok<ASGLU>

    switch lower(action)
        case 'init'
            return;

        case 'save_scopes'
            save_scopes_from_base(here);
            return;

        case 'compile'
            compile_sfunctions(here, true);
            return;

        case 'model'
            build_simulink_model(here, mdl, cfg);
            return;

        case 'rebuild'
            compile_sfunctions(here, true);
            build_simulink_model(here, mdl, cfg);
            return;

        case 'run'
            compile_sfunctions(here, false);
            if ~exist(slx_path, 'file')
                build_simulink_model(here, mdl, cfg);
            end
            execute_and_plot(here, mdl, cfg);

        otherwise
            error('未知参数 "%s"。可选: ''run'' | ''init'' | ''save_scopes'' | ''compile'' | ''model'' | ''rebuild''', action);
    end
end

%% ========================================================================
%  1. 参数初始化（简洁统一命名：pmsm / mpc / cfg / fault）
%  ========================================================================
function [pmsm, mpc, cfg, fault] = load_params_to_base()
    % --- 1.1 永磁同步电机参数 (100 W 表贴式 SPMSM) ---
    pmsm.Rs    = 0.50;      % 定子电阻 (Ohm)
    pmsm.Ls    = 1.0e-3;    % 定子电感 Ld = Lq (H)
    pmsm.psi_f = 0.015;     % 永磁体磁链 (Wb)
    pmsm.P     = 4;         % 极对数
    pmsm.J     = 0.000080;  % 转动惯量 (kg*m^2)
    pmsm.B     = 0.00010;   % 粘性阻尼系数 (N*m*s/rad)
    pmsm.Vbus  = 24.0;      % 标称母线电压 (V)
    pmsm.Imax  = 12.0;      % 峰值电流上限 (A)
    pmsm.Tcog  = 0.005;     % 6 次谐波齿槽转矩幅值 (N*m)

    % 传给 sfun_pmsm_plant 的 8 维参数向量
    pmsm_vec = [pmsm.Rs, pmsm.Ls, pmsm.psi_f, pmsm.P, ...
                pmsm.J,  pmsm.B,  pmsm.Vbus,  pmsm.Imax];

    % --- 1.2 FCS-MPC 内环权重与速度外环 PI 参数 ---
    mpc.fs     = 20000.0;       % 控制频率 (20 kHz)
    mpc.Ts     = 1.0 / mpc.fs;  % 控制周期 (50 us)
    mpc.w_id   = 1.0;           % d 轴电流跟踪权重
    mpc.w_iq   = 1.0;           % q 轴电流跟踪权重
    mpc.w_sw   = 0.045;         % 开关换相次数惩罚权重
    mpc.w_cmv  = 0.020;         % 共模电压抑制权重
    mpc.kp     = 0.045;         % 速度环比例增益 Kp (A/RPM)
    mpc.ki     = 0.80;          % 速度环积分增益 Ki (A/(RPM*s))
    mpc.iq_max = 8.0;           % q 轴参考电流限幅 (A)

    % 传给 sfun_mpc_controller 的 7 维参数向量
    mpc_vec = [mpc.w_id, mpc.w_iq, mpc.w_sw, mpc.w_cmv, ...
               mpc.kp,   mpc.ki,   mpc.iq_max];

    % --- 1.3 仿真步长与测试工况配置 ---
    cfg.Ts_ctrl   = mpc.Ts;     % 控制器离散周期 (50 us)
    cfg.Ts_sim    = 1.0e-5;     % 连续求解器步长 (10 us, ode4)
    cfg.T_end     = 2.0;        % 仿真总时长 (s)
    cfg.w_ref     = 1800.0;     % 目标稳态转速 (RPM)
    cfg.t_ramp    = 0.15;       % 软启动斜坡时长 (s)
    cfg.t_load    = 0.8;        % 突加负载时刻 (s)
    cfg.T_load    = 0.10;       % 负载转矩幅值 (N*m)
    cfg.v_dc      = 24.0;       % 标称母线电压 (V)
    cfg.t_sag     = 1.3;        % 母线跌落开始时刻 (s)
    cfg.v_sag     = 6.0;        % 母线跌落深度 (24V -> 18V)
    cfg.d_sag     = 0.3;        % 母线跌落持续时间 (s)

    % --- 1.4 电流传感器故障注入（默认关闭）---
    fault.enable  = 0;          % 0=正常，1=使能 A 相偏置故障
    fault.t_on    = 1.5;        % 故障注入时刻 (s)
    fault.offset  = 2.0;        % A 相直流偏置 (A)

    % 写入 Base Workspace 供 Simulink 模块直接引用
    assignin('base', 'pmsm',     pmsm);
    assignin('base', 'pmsm_vec', pmsm_vec);
    assignin('base', 'mpc',      mpc);
    assignin('base', 'mpc_vec',  mpc_vec);
    assignin('base', 'cfg',      cfg);
    assignin('base', 'fault',    fault);
end

%% ========================================================================
%  2. 编译两个自包含单文件 C-MEX S-Function
%  ========================================================================
function compile_sfunctions(here, force)
    targets = {'sfun_mpc_controller', 'sfun_pmsm_plant'};
    ext = mexext;

    for i = 1:numel(targets)
        name     = targets{i};
        c_file   = fullfile(here, [name, '.c']);
        mex_file = fullfile(here, [name, '.', ext]);

        if force || ~exist(mex_file, 'file')
            fprintf('正在编译 %s.c -> %s.%s ...\n', name, name, ext);
            mex(c_file, '-outdir', here);
        end
    end
end

%% ========================================================================
%  3. 构建零交叉、分区域 Simulink 模型（采用 Goto/From 消除飞线）
%  ========================================================================
function build_simulink_model(here, mdl, cfg)
    slx_path = fullfile(here, [mdl, '.slx']);
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    if exist(slx_path, 'file'), delete(slx_path); end

    fprintf('正在生成 Simulink 模型: %s.slx ...\n', mdl);
    new_system(mdl);
    load_system('simulink');

    cb_init = 'addpath(fileparts(get_param(bdroot,''FileName''))); run_mpc_sim(''init'');';
    cb_stop = 'addpath(fileparts(get_param(bdroot,''FileName''))); run_mpc_sim(''save_scopes'');';

    set_param(mdl, ...
        'SolverType',   'Fixed-step', ...
        'Solver',       'ode4', ...
        'FixedStep',    num2str(cfg.Ts_sim), ...
        'StopTime',     num2str(cfg.T_end), ...
        'SaveTime',     'on', ...
        'TimeSaveName', 'tout', ...
        'SaveOutput',   'off', ...
        'PreLoadFcn',   cb_init, ...
        'InitFcn',      cb_init, ...
        'StopFcn',      cb_stop);

    % =====================================================================
    % 区域 1：左侧工况信号源 (x = 40..330, y = 40..310)
    % =====================================================================
    add_block('built-in/Note', [mdl, '/【1. 工况给定】'], 'Position', [150, 15, 150, 15], 'FontSize', 12, 'FontWeight', 'bold');

    % 1.1 目标转速给定：斜坡 -> 限幅 -> Goto(w_ref)
    add_block('simulink/Sources/Ramp', [mdl, '/转速斜坡'], ...
        'slope', 'cfg.w_ref / max(cfg.t_ramp, 1e-6)', 'start', '0', 'X0', '0', ...
        'Position', [40, 45, 85, 75]);
    add_block('simulink/Discontinuities/Saturation', [mdl, '/转速限幅'], ...
        'UpperLimit', 'cfg.w_ref', 'LowerLimit', '0', ...
        'Position', [135, 45, 180, 75]);
    add_goto(mdl, 'w_ref', [230, 50, 295, 70]);
    add_line(mdl, '转速斜坡/1', '转速限幅/1', 'autorouting', 'on');
    add_line(mdl, '转速限幅/1', 'Goto_w_ref/1', 'autorouting', 'on');

    % 1.2 直流母线电压：跌落开始 + 跌落恢复 -> 求和 -> Goto(v_dc)
    add_block('simulink/Sources/Step', [mdl, '/母线跌落'], ...
        'Time', 'cfg.t_sag', 'Before', 'cfg.v_dc', 'After', 'cfg.v_dc - cfg.v_sag', ...
        'SampleTime', '0', 'Position', [40, 125, 85, 155]);
    add_block('simulink/Sources/Step', [mdl, '/母线恢复'], ...
        'Time', 'cfg.t_sag + cfg.d_sag', 'Before', '0', 'After', 'cfg.v_sag', ...
        'SampleTime', '0', 'Position', [40, 175, 85, 205]);
    add_block('simulink/Math Operations/Sum', [mdl, '/母线电压'], ...
        'Inputs', '++', 'Position', [145, 150, 175, 180]);
    add_goto(mdl, 'v_dc', [230, 155, 295, 175]);
    add_line(mdl, '母线跌落/1', '母线电压/1', 'autorouting', 'on');
    add_line(mdl, '母线恢复/1', '母线电压/2', 'autorouting', 'on');
    add_line(mdl, '母线电压/1', 'Goto_v_dc/1', 'autorouting', 'on');

    % 1.3 外部负载转矩阶跃 -> Goto(T_load)
    add_block('simulink/Sources/Step', [mdl, '/负载阶跃'], ...
        'Time', 'cfg.t_load', 'Before', '0', 'After', 'cfg.T_load', ...
        'SampleTime', '0', 'Position', [40, 255, 85, 285]);
    add_goto(mdl, 'T_load', [230, 260, 295, 280]);
    add_line(mdl, '负载阶跃/1', 'Goto_T_load/1', 'autorouting', 'on');

    % =====================================================================
    % 区域 2：主闭环核心（FCS-MPC 控制器 -> 永磁同步电机，水平无交叉）
    % =====================================================================
    add_block('built-in/Note', [mdl, '/【2. FCS-MPC 主闭环控制】'], 'Position', [820, 15, 820, 15], 'FontSize', 12, 'FontWeight', 'bold');

    % 2.1 控制器 5 路输入（使用 From 标签整齐排列在 Mux 左侧）
    ctrl_in_tags = {'i_abc', 'theta_e', 'w_m', 'w_ref', 'v_dc'};
    add_block('simulink/Signal Routing/Mux', [mdl, '/Mux_CtrlIn'], ...
        'Inputs', '5', 'ShowName', 'off', 'Position', [480, 60, 485, 260]);
    for k = 1:5
        y = 70 + (k - 1) * 40;
        f_name = add_from(mdl, ctrl_in_tags{k}, sprintf('in%d', k), [385, y, 450, y + 20]);
        add_line(mdl, [f_name, '/1'], sprintf('Mux_CtrlIn/%d', k), 'autorouting', 'on');
    end

    % 2.2 FCS-MPC 控制器核心模块（浅蓝色高亮）
    add_block('simulink/User-Defined Functions/S-Function', [mdl, '/FCS-MPC控制器'], ...
        'FunctionName', 'sfun_mpc_controller', 'Parameters', 'cfg.Ts_ctrl, mpc_vec', ...
        'BackgroundColor', 'lightBlue', 'Position', [520, 125, 690, 195]);
    add_block('simulink/Signal Routing/Demux', [mdl, '/Demux_CtrlOut'], ...
        'Outputs', '[3, 1, 2, 2, 1, 1, 1, 1, 1, 1]', 'ShowName', 'off', ...
        'Position', [730, 45, 735, 345]);
    add_line(mdl, 'Mux_CtrlIn/1', 'FCS-MPC控制器/1', 'autorouting', 'on');
    add_line(mdl, 'FCS-MPC控制器/1', 'Demux_CtrlOut/1', 'autorouting', 'on');

    % 控制器 10 路分路输出：端口 1(S_abc) 接 Goto 并直连电机；其余全部整齐接 Goto/Terminator
    ctrl_out_tags = {'S_abc', 'vec_opt', '', 'idq_ref', '', 'v_cm', 'p_loss', 'eff', 'f_sw', 'j_opt'};
    for k = 1:10
        y = 50 + (k - 1) * 30;
        if isempty(ctrl_out_tags{k})
            t_name = sprintf('Term_Ctrl_%d', k);
            add_block('simulink/Sinks/Terminator', [mdl, '/', t_name], ...
                'ShowName', 'off', 'Position', [775, y, 795, y + 16]);
            add_line(mdl, sprintf('Demux_CtrlOut/%d', k), [t_name, '/1'], 'autorouting', 'on');
        else
            g_name = add_goto(mdl, ctrl_out_tags{k}, [775, y, 845, y + 18]);
            add_line(mdl, sprintf('Demux_CtrlOut/%d', k), [g_name, '/1'], 'autorouting', 'on');
        end
    end

    % 2.3 永磁同步电机本体（黄色高亮）
    plant_in_tags = {'S_abc', 'T_load', 'v_dc'};
    add_block('simulink/Signal Routing/Mux', [mdl, '/Mux_PlantIn'], ...
        'Inputs', '3', 'ShowName', 'off', 'Position', [1005, 100, 1010, 220]);
    for k = 1:3
        y = 110 + (k - 1) * 40;
        f_name = add_from(mdl, plant_in_tags{k}, sprintf('plt%d', k), [910, y, 975, y + 20]);
        add_line(mdl, [f_name, '/1'], sprintf('Mux_PlantIn/%d', k), 'autorouting', 'on');
    end

    add_block('simulink/User-Defined Functions/S-Function', [mdl, '/永磁同步电机'], ...
        'FunctionName', 'sfun_pmsm_plant', 'Parameters', 'pmsm_vec, pmsm.Tcog', ...
        'BackgroundColor', 'yellow', 'Position', [1045, 125, 1215, 195]);
    add_block('simulink/Signal Routing/Demux', [mdl, '/Demux_PlantOut'], ...
        'Outputs', '[3, 1, 1, 1, 1, 2]', 'ShowName', 'off', ...
        'Position', [1255, 70, 1260, 250]);
    add_line(mdl, 'Mux_PlantIn/1', '永磁同步电机/1', 'autorouting', 'on');
    add_line(mdl, '永磁同步电机/1', 'Demux_PlantOut/1', 'autorouting', 'on');

    % 电机 6 路分路输出：整齐接 Goto 标签
    plant_out_tags = {'i_abc_raw', 'theta_e', 'w_m', '', 'T_e', 'i_dq'};
    for k = 1:6
        y = 75 + (k - 1) * 30;
        if isempty(plant_out_tags{k})
            add_block('simulink/Sinks/Terminator', [mdl, '/Term_Plant_we'], ...
                'ShowName', 'off', 'Position', [1300, y, 1320, y + 16]);
            add_line(mdl, sprintf('Demux_PlantOut/%d', k), 'Term_Plant_we/1', 'autorouting', 'on');
        else
            g_name = add_goto(mdl, plant_out_tags{k}, [1300, y, 1375, y + 18]);
            add_line(mdl, sprintf('Demux_PlantOut/%d', k), [g_name, '/1'], 'autorouting', 'on');
        end
    end

    % =====================================================================
    % 区域 3：左下电流传感器故障注入（默认关闭，独立不干扰主环路）
    % =====================================================================
    add_block('built-in/Note', [mdl, '/【3. 电流故障注入（默认关闭）】'], 'Position', [180, 365, 180, 365], 'FontSize', 12, 'FontWeight', 'bold');

    f_raw = add_from(mdl, 'i_abc_raw', 'flt', [40, 395, 115, 415]);
    add_block('simulink/Sources/Step', [mdl, '/A相偏置'], ...
        'Time', 'fault.t_on', 'Before', '0', 'After', 'fault.offset * fault.enable', ...
        'SampleTime', '0', 'Position', [40, 440, 85, 470]);
    add_block('simulink/Sources/Constant', [mdl, '/BC零偏置'], ...
        'Value', '[0; 0]', 'Position', [40, 485, 85, 515]);
    add_block('simulink/Signal Routing/Mux', [mdl, '/Mux_Fault'], ...
        'Inputs', '2', 'ShowName', 'off', 'Position', [135, 445, 140, 505]);
    add_block('simulink/Math Operations/Sum', [mdl, '/故障叠加'], ...
        'Inputs', '++', 'Position', [195, 425, 225, 455]);
    g_iabc = add_goto(mdl, 'i_abc', [270, 430, 335, 450]);

    add_line(mdl, 'A相偏置/1',   'Mux_Fault/1', 'autorouting', 'on');
    add_line(mdl, 'BC零偏置/1',  'Mux_Fault/2', 'autorouting', 'on');
    add_line(mdl, [f_raw, '/1'], '故障叠加/1',  'autorouting', 'on');
    add_line(mdl, 'Mux_Fault/1', '故障叠加/2',  'autorouting', 'on');
    add_line(mdl, '故障叠加/1',  [g_iabc, '/1'],'autorouting', 'on');

    % =====================================================================
    % 区域 4：底部示波器与数据记录区（3 列并排，整齐清晰）
    % =====================================================================
    add_block('built-in/Note', [mdl, '/【4. 示波器与数据记录】'], 'Position', [870, 365, 870, 365], 'FontSize', 12, 'FontWeight', 'bold');

    % --- 4.1 转速与转矩组 (x = 400..700) ---
    f1 = add_from(mdl, 'w_ref',  'log1', [400, 395, 465, 415]);
    f2 = add_from(mdl, 'w_m',    'log1', [400, 425, 465, 445]);
    add_block('simulink/Signal Routing/Mux', [mdl, '/Mux_Spd'], 'Inputs', '2', 'ShowName', 'off', 'Position', [495, 395, 500, 445]);
    add_block('simulink/Sinks/To Workspace', [mdl, '/记录_转速'], 'VariableName', 'log_speed', 'SaveFormat', 'Array', 'Position', [540, 395, 625, 425]);

    f3 = add_from(mdl, 'T_e',    'log1', [400, 475, 465, 495]);
    f4 = add_from(mdl, 'T_load', 'log1', [400, 505, 465, 525]);
    add_block('simulink/Signal Routing/Mux', [mdl, '/Mux_Trq'], 'Inputs', '2', 'ShowName', 'off', 'Position', [495, 475, 500, 525]);
    add_block('simulink/Sinks/To Workspace', [mdl, '/记录_转矩'], 'VariableName', 'log_torque', 'SaveFormat', 'Array', 'Position', [540, 505, 625, 535]);

    add_block('simulink/Sinks/Scope', [mdl, '/示波器_转速与转矩'], 'NumInputPorts', '2', 'BackgroundColor', 'green', 'Position', [660, 435, 705, 495]);

    add_line(mdl, [f1, '/1'], 'Mux_Spd/1', 'autorouting', 'on');
    add_line(mdl, [f2, '/1'], 'Mux_Spd/2', 'autorouting', 'on');
    add_line(mdl, 'Mux_Spd/1', '记录_转速/1', 'autorouting', 'on');
    add_line(mdl, 'Mux_Spd/1', '示波器_转速与转矩/1', 'autorouting', 'on');
    add_line(mdl, [f3, '/1'], 'Mux_Trq/1', 'autorouting', 'on');
    add_line(mdl, [f4, '/1'], 'Mux_Trq/2', 'autorouting', 'on');
    add_line(mdl, 'Mux_Trq/1', '记录_转矩/1', 'autorouting', 'on');
    add_line(mdl, 'Mux_Trq/1', '示波器_转速与转矩/2', 'autorouting', 'on');

    % --- 4.2 三相与 dq 电流组 (x = 760..1060) ---
    f5 = add_from(mdl, 'i_abc',   'log2', [760, 405, 825, 425]);
    add_block('simulink/Sinks/To Workspace', [mdl, '/记录_三相电流'], 'VariableName', 'log_iabc', 'SaveFormat', 'Array', 'Position', [895, 395, 980, 425]);

    f6 = add_from(mdl, 'i_dq',    'log2', [760, 475, 825, 495]);
    f7 = add_from(mdl, 'idq_ref', 'log2', [760, 505, 825, 525]);
    add_block('simulink/Signal Routing/Mux', [mdl, '/Mux_DQ'], 'Inputs', '2', 'ShowName', 'off', 'Position', [855, 475, 860, 525]);
    add_block('simulink/Sinks/To Workspace', [mdl, '/记录_dq电流'], 'VariableName', 'log_idq', 'SaveFormat', 'Array', 'Position', [895, 505, 980, 535]);

    add_block('simulink/Sinks/Scope', [mdl, '/示波器_电流'], 'NumInputPorts', '2', 'BackgroundColor', 'green', 'Position', [1015, 435, 1060, 495]);

    add_line(mdl, [f5, '/1'], '记录_三相电流/1', 'autorouting', 'on');
    add_line(mdl, [f5, '/1'], '示波器_电流/1', 'autorouting', 'on');
    add_line(mdl, [f6, '/1'], 'Mux_DQ/1', 'autorouting', 'on');
    add_line(mdl, [f7, '/1'], 'Mux_DQ/2', 'autorouting', 'on');
    add_line(mdl, 'Mux_DQ/1', '记录_dq电流/1', 'autorouting', 'on');
    add_line(mdl, 'Mux_DQ/1', '示波器_电流/2', 'autorouting', 'on');

    % --- 4.3 开关状态与功率指标组 (x = 1120..1430) ---
    f8 = add_from(mdl, 'S_abc',   'log3', [1120, 395, 1185, 415]);
    f9 = add_from(mdl, 'vec_opt', 'log3', [1120, 425, 1185, 445]);
    add_block('simulink/Signal Routing/Mux', [mdl, '/Mux_Sw'], 'Inputs', '2', 'ShowName', 'off', 'Position', [1215, 395, 1220, 445]);
    add_block('simulink/Sinks/To Workspace', [mdl, '/记录_开关矢量'], 'VariableName', 'log_sw', 'SaveFormat', 'Array', 'Position', [1255, 395, 1340, 425]);

    pe_tags = {'v_cm', 'p_loss', 'eff', 'f_sw', 'j_opt'};
    add_block('simulink/Signal Routing/Mux', [mdl, '/Mux_PE'], 'Inputs', '5', 'ShowName', 'off', 'Position', [1215, 470, 1220, 590]);
    for k = 1:5
        y = 472 + (k - 1) * 24;
        fp = add_from(mdl, pe_tags{k}, 'log3', [1120, y, 1185, y + 18]);
        add_line(mdl, [fp, '/1'], sprintf('Mux_PE/%d', k), 'autorouting', 'on');
    end
    add_block('simulink/Sinks/To Workspace', [mdl, '/记录_功率指标'], 'VariableName', 'log_pe', 'SaveFormat', 'Array', 'Position', [1255, 550, 1340, 580]);

    add_block('simulink/Sinks/Scope', [mdl, '/示波器_开关与功率'], 'NumInputPorts', '2', 'BackgroundColor', 'green', 'Position', [1375, 455, 1420, 515]);

    add_line(mdl, [f8, '/1'], 'Mux_Sw/1', 'autorouting', 'on');
    add_line(mdl, [f9, '/1'], 'Mux_Sw/2', 'autorouting', 'on');
    add_line(mdl, 'Mux_Sw/1', '记录_开关矢量/1', 'autorouting', 'on');
    add_line(mdl, 'Mux_Sw/1', '示波器_开关与功率/1', 'autorouting', 'on');
    add_line(mdl, 'Mux_PE/1', '记录_功率指标/1', 'autorouting', 'on');
    add_line(mdl, 'Mux_PE/1', '示波器_开关与功率/2', 'autorouting', 'on');

    % 母线电压记录（紧邻左下区）
    fv = add_from(mdl, 'v_dc', 'log4', [40, 555, 105, 575]);
    add_block('simulink/Sinks/To Workspace', [mdl, '/记录_母线电压'], 'VariableName', 'log_vdc', 'SaveFormat', 'Array', 'Position', [150, 550, 235, 580]);
    add_line(mdl, [fv, '/1'], '记录_母线电压/1', 'autorouting', 'on');

    % 保存并关闭
    save_system(mdl, slx_path);
    close_system(mdl);
    fprintf('模型已保存: %s\n', slx_path);
end

% 辅助：创建隐藏模块名的 Goto 标签
function name = add_goto(mdl, tag, pos)
    name = ['Goto_', tag];
    add_block('simulink/Signal Routing/Goto', [mdl, '/', name], ...
        'GotoTag', tag, 'ShowName', 'off', 'Position', pos);
end

% 辅助：创建隐藏模块名的 From 标签
function name = add_from(mdl, tag, suffix, pos)
    name = ['From_', tag, '_', suffix];
    add_block('simulink/Signal Routing/From', [mdl, '/', name], ...
        'GotoTag', tag, 'ShowName', 'off', 'Position', pos);
end

%% ========================================================================
%  4. 运行仿真、导出示波器图片、统计指标并弹出 2x3 总览图
%  ========================================================================
function execute_and_plot(here, mdl, cfg)
    fprintf('正在运行 Simulink 仿真: %s (时长 %.1f s)...\n', mdl, cfg.T_end);

    setappdata(0, 'run_mpc_sim_script_mode', true);
    cleanupObj = onCleanup(@() rmappdata_safe('run_mpc_sim_script_mode'));

    tic;
    simOut = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
    clear cleanupObj;
    fprintf('仿真完成，耗时 %.2f s\n', toc);

    % 1. 导出 3 张示波器高清图片至 result/
    t          = simOut.get('tout');
    log_speed  = simOut.get('log_speed');
    log_torque = simOut.get('log_torque');
    log_iabc   = simOut.get('log_iabc');
    log_idq    = simOut.get('log_idq');
    log_sw     = simOut.get('log_sw');
    log_pe     = simOut.get('log_pe');
    log_vdc    = simOut.get('log_vdc');

    save_scope_figures(here, t, log_speed, log_torque, log_iabc, log_idq, log_sw, log_pe, log_vdc);

    % 2. 重采样对齐控制周期信号，用于指标计算与总览图
    if size(log_pe, 1) ~= length(t)
        t_ctrl     = linspace(0, t(end), size(log_pe, 1))';
        v_cm       = interp1(t_ctrl, log_pe(:, 1), t, 'linear', 'extrap');
        p_loss     = interp1(t_ctrl, log_pe(:, 2), t, 'linear', 'extrap');
        efficiency = interp1(t_ctrl, log_pe(:, 3), t, 'linear', 'extrap');
        f_sw       = interp1(t_ctrl, log_pe(:, 4), t, 'linear', 'extrap');
    else
        v_cm       = log_pe(:, 1);
        p_loss     = log_pe(:, 2);
        efficiency = log_pe(:, 3);
        f_sw       = log_pe(:, 4);
    end

    if size(log_vdc, 1) ~= length(t)
        v_dc = interp1(linspace(0, t(end), size(log_vdc, 1))', log_vdc(:, 1), t, 'previous', 'extrap');
    else
        v_dc = log_vdc(:, 1);
    end

    % 3. 统计稳态与带载性能指标
    idx_ss   = (t >= 0.5) & (t <= 0.75);
    idx_load = (t >= 1.0) & (t <= 1.25);

    w_mean    = mean(log_speed(idx_ss, 2));
    w_err     = abs(w_mean - cfg.w_ref);
    Te_mean   = mean(log_torque(idx_load, 1));
    Te_ripple = max(log_torque(idx_load, 1)) - min(log_torque(idx_load, 1));

    fprintf('\n------------------------------------------------------------------\n');
    fprintf('  FCS-MPC 仿真性能指标:\n');
    fprintf('  稳态转速 (0.50~0.75s): %.1f RPM (误差 %.2f RPM, %.3f%%)\n', ...
        w_mean, w_err, w_err / cfg.w_ref * 100);
    fprintf('  带载转矩 (1.00~1.25s): %.3f N*m (目标 %.2f N*m, 脉动 %.4f N*m)\n', ...
        Te_mean, cfg.T_load, Te_ripple);
    fprintf('  平均开关频率:          %.2f kHz\n', mean(f_sw(idx_load)) / 1000);
    fprintf('  逆变器总损耗 / 效率:   %.3f W / %.2f%%\n', mean(p_loss(idx_load)), mean(efficiency(idx_load)));
    fprintf('  共模电压峰值:          %.2f V\n', max(abs(v_cm(idx_load))));
    fprintf('------------------------------------------------------------------\n');

    % 4. 弹出 2x3 总览图
    figure('Name', 'FCS-MPC PMSM 仿真结果总览', 'Color', 'w', 'Position', [80, 60, 1200, 720]);

    subplot(2, 3, 1);
    plot(t, log_speed(:, 1), '--k', 'LineWidth', 1.4); hold on;
    plot(t, log_speed(:, 2), 'b', 'LineWidth', 1.5);
    grid on; title('转速跟踪'); xlabel('Time (s)'); ylabel('RPM');
    legend('\omega_{ref}', '\omega_m', 'Location', 'southeast');

    subplot(2, 3, 2);
    plot(t, log_torque(:, 1), 'Color', [0.85, 0.33, 0.10], 'LineWidth', 1.2); hold on;
    plot(t, log_torque(:, 2), '--k', 'LineWidth', 1.5);
    grid on; title('电磁转矩 vs 负载转矩'); xlabel('Time (s)'); ylabel('N\cdotm');
    legend('T_e', 'T_L', 'Location', 'northeast');

    subplot(2, 3, 3);
    plot(t, log_idq(:, 1), 'b', t, log_idq(:, 3), '--k', ...
         t, log_idq(:, 2), 'Color', [0.85, 0.33, 0.10]); hold on;
    plot(t, log_idq(:, 4), '--r', 'LineWidth', 1.2);
    grid on; title('d-q 轴电流'); xlabel('Time (s)'); ylabel('A');
    legend('i_d', 'i_d^*', 'i_q', 'i_q^*', 'Location', 'northeast');

    subplot(2, 3, 4);
    plot(t, log_iabc(:, 1), t, log_iabc(:, 2), t, log_iabc(:, 3));
    grid on; title('三相定子电流 (abc)'); xlabel('Time (s)'); ylabel('A');
    legend('i_a', 'i_b', 'i_c', 'Location', 'northeast');

    subplot(2, 3, 5);
    plot(t, v_dc, 'r', 'LineWidth', 1.5);
    grid on; title('直流母线电压 V_{dc}'); xlabel('Time (s)'); ylabel('V');
    ylim([min(v_dc) - 2, max(v_dc) + 2]);

    subplot(2, 3, 6);
    yyaxis left;  plot(t, f_sw / 1000, 'b', 'LineWidth', 1.3); ylabel('f_{sw} (kHz)');
    yyaxis right; plot(t, efficiency, 'Color', [0.18, 0.62, 0.30], 'LineWidth', 1.3); ylabel('效率 (%)'); ylim([0, 105]);
    grid on; title('开关频率与逆变器效率'); xlabel('Time (s)');
end

%% ========================================================================
%  5. 自动导出 3 个示波器高清图片至 result/ 文件夹
%  ========================================================================
function save_scopes_from_base(here)
    if isappdata(0, 'run_mpc_sim_script_mode') && getappdata(0, 'run_mpc_sim_script_mode')
        return;
    end

    if evalin('base', 'exist(''out'', ''var'') && isa(out, ''Simulink.SimulationOutput'')')
        outObj = evalin('base', 'out');
        req = {'tout', 'log_speed', 'log_torque', 'log_iabc', 'log_idq', 'log_sw', 'log_pe', 'log_vdc'};
        for i = 1:numel(req)
            if isempty(outObj.find(req{i})), return; end
        end
        save_scope_figures(here, ...
            outObj.get('tout'), outObj.get('log_speed'), outObj.get('log_torque'), ...
            outObj.get('log_iabc'), outObj.get('log_idq'), outObj.get('log_sw'), ...
            outObj.get('log_pe'), outObj.get('log_vdc'));
    elseif evalin('base', 'exist(''tout'', ''var'') && exist(''log_speed'', ''var'')')
        save_scope_figures(here, ...
            evalin('base', 'tout'), evalin('base', 'log_speed'), evalin('base', 'log_torque'), ...
            evalin('base', 'log_iabc'), evalin('base', 'log_idq'), evalin('base', 'log_sw'), ...
            evalin('base', 'log_pe'), evalin('base', 'log_vdc'));
    end
end

function save_scope_figures(here, t, log_speed, log_torque, log_iabc, log_idq, log_sw, log_pe, log_vdc)
    result_dir = fullfile(here, 'result');
    if ~exist(result_dir, 'dir')
        mkdir(result_dir);
    end

    c_blue   = [0.00, 0.45, 0.74];
    c_orange = [0.85, 0.33, 0.10];
    c_green  = [0.18, 0.62, 0.30];
    c_purple = [0.49, 0.18, 0.56];
    c_red    = [0.75, 0.12, 0.18];
    c_dark   = [0.15, 0.15, 0.15];

    t_sw = linspace(t(1), t(end), size(log_sw, 1))';
    t_pe = linspace(t(1), t(end), size(log_pe, 1))';

    % 1. 示波器_转速与转矩
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 960, 620]);
    subplot(2, 1, 1);
    plot(t, log_speed(:, 1), '--', 'Color', c_dark, 'LineWidth', 1.5, 'DisplayName', '参考转速 \omega_{ref}'); hold on;
    plot(t, log_speed(:, 2), '-',  'Color', c_blue, 'LineWidth', 1.6, 'DisplayName', '实际转速 \omega_m');
    grid on; box on; xlim([t(1), t(end)]);
    title('示波器\_转速与转矩 — 端口 1: 转速跟踪', 'FontWeight', 'bold');
    xlabel('Time (s)'); ylabel('Speed (RPM)'); legend('Location', 'southeast');

    subplot(2, 1, 2);
    plot(t, log_torque(:, 1), '-',  'Color', c_orange, 'LineWidth', 1.2, 'DisplayName', '电磁转矩 T_e'); hold on;
    plot(t, log_torque(:, 2), '--', 'Color', c_dark,   'LineWidth', 1.6, 'DisplayName', '负载转矩 T_L');
    grid on; box on; xlim([t(1), t(end)]);
    title('示波器\_转速与转矩 — 端口 2: 电磁转矩与负载转矩', 'FontWeight', 'bold');
    xlabel('Time (s)'); ylabel('Torque (N\cdotm)'); legend('Location', 'northeast');
    export_scope_png(fig, fullfile(result_dir, 'Scope_Speed_and_Torque.png'));

    % 2. 示波器_电流
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 960, 620]);
    subplot(2, 1, 1);
    plot(t, log_iabc(:, 1), 'Color', c_blue,   'LineWidth', 1.0, 'DisplayName', 'i_a'); hold on;
    plot(t, log_iabc(:, 2), 'Color', c_green,  'LineWidth', 1.0, 'DisplayName', 'i_b');
    plot(t, log_iabc(:, 3), 'Color', c_purple, 'LineWidth', 1.0, 'DisplayName', 'i_c');
    grid on; box on; xlim([t(1), t(end)]);
    title('示波器\_电流 — 端口 1: 三相定子电流 (a-b-c)', 'FontWeight', 'bold');
    xlabel('Time (s)'); ylabel('Current (A)'); legend('Location', 'northeast');

    subplot(2, 1, 2);
    plot(t, log_idq(:, 1), '-',  'Color', c_blue,   'LineWidth', 1.2, 'DisplayName', 'i_d'); hold on;
    plot(t, log_idq(:, 3), '--', 'Color', c_dark,   'LineWidth', 1.3, 'DisplayName', 'i_d^*');
    plot(t, log_idq(:, 2), '-',  'Color', c_orange, 'LineWidth', 1.2, 'DisplayName', 'i_q');
    plot(t, log_idq(:, 4), '--', 'Color', c_red,    'LineWidth', 1.3, 'DisplayName', 'i_q^*');
    grid on; box on; xlim([t(1), t(end)]);
    title('示波器\_电流 — 端口 2: 同步坐标系 d-q 电流', 'FontWeight', 'bold');
    xlabel('Time (s)'); ylabel('Current (A)'); legend('Location', 'northeast');
    export_scope_png(fig, fullfile(result_dir, 'Scope_Currents.png'));

    % 3. 示波器_开关与功率
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 960, 760]);
    subplot(3, 1, 1);
    stairs(t_sw, log_sw(:, 4), 'Color', [0.12, 0.24, 0.58], 'LineWidth', 1.2, 'DisplayName', '最优矢量 V_0..V_7');
    grid on; box on;
    if t(end) >= 0.85
        xlim([0.80, 0.85]);
        title('示波器\_开关与功率 — 端口 1: 最优开关矢量序列 (0.80~0.85 s 局部放大)', 'FontWeight', 'bold');
    else
        xlim([t(1), t(end)]);
        title('示波器\_开关与功率 — 端口 1: 最优开关矢量序列', 'FontWeight', 'bold');
    end
    yticks(0:7); ylim([-0.5, 7.5]);
    xlabel('Time (s)'); ylabel('Vector'); legend('Location', 'northeast');

    subplot(3, 1, 2);
    plot(t_pe, log_pe(:, 1), 'Color', c_red,    'LineWidth', 0.9, 'DisplayName', '共模电压 V_{cm} (V)'); hold on;
    plot(t_pe, log_pe(:, 2), 'Color', c_orange, 'LineWidth', 1.3, 'DisplayName', '总损耗 P_{loss} (W)');
    plot(t_pe, log_pe(:, 5), 'Color', c_purple, 'LineWidth', 1.1, 'DisplayName', '最小代价 J_{opt}');
    grid on; box on; xlim([t(1), t(end)]);
    title('示波器\_开关与功率 — 端口 2a: 共模电压、总损耗与最小代价', 'FontWeight', 'bold');
    xlabel('Time (s)'); ylabel('V / W / Cost'); legend('Location', 'northeast');

    subplot(3, 1, 3);
    yyaxis left;
    plot(t_pe, log_pe(:, 4) / 1000, 'Color', c_blue, 'LineWidth', 1.4, 'DisplayName', '平均开关频率 f_{sw} (kHz)');
    ylabel('f_{sw} (kHz)');
    yyaxis right;
    plot(t_pe, log_pe(:, 3), 'Color', c_green, 'LineWidth', 1.4, 'DisplayName', '转换效率 \eta (%)');
    ylabel('Efficiency (%)'); ylim([0, 105]);
    grid on; box on; xlim([t(1), t(end)]);
    title('示波器\_开关与功率 — 端口 2b: 平均开关频率与逆变器效率', 'FontWeight', 'bold');
    xlabel('Time (s)'); legend('Location', 'southeast');
    export_scope_png(fig, fullfile(result_dir, 'Scope_Power_Electronics.png'));

    % --- 4. 独立单图导出（每个物理量单独成图，互不重叠）---
    t_vdc = linspace(t(1), t(end), size(log_vdc, 1))';
    pos_single = [120, 120, 920, 420];

    % 01. 转速跟踪
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    plot(t, log_speed(:, 1), '--', 'Color', c_dark, 'LineWidth', 1.6, 'DisplayName', '参考转速 \omega_{ref}'); hold on;
    plot(t, log_speed(:, 2), '-',  'Color', c_blue, 'LineWidth', 1.8, 'DisplayName', '实际转速 \omega_m');
    style_single_ax(gca, '转速跟踪响应', 'Time (s)', 'Speed (RPM)', [t(1), t(end)]);
    legend('Location', 'southeast');
    export_scope_png(fig, fullfile(result_dir, '01_转速跟踪.png'));

    % 02. 电磁转矩与负载转矩
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    plot(t, log_torque(:, 1), '-',  'Color', c_orange, 'LineWidth', 1.3, 'DisplayName', '电磁转矩 T_e'); hold on;
    plot(t, log_torque(:, 2), '--', 'Color', c_dark,   'LineWidth', 1.8, 'DisplayName', '负载转矩 T_L');
    style_single_ax(gca, '电磁转矩 vs 负载转矩', 'Time (s)', 'Torque (N\cdotm)', [t(1), t(end)]);
    legend('Location', 'northeast');
    export_scope_png(fig, fullfile(result_dir, '02_电磁转矩与负载转矩.png'));

    % 03. 三相定子电流
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    plot(t, log_iabc(:, 1), 'Color', c_blue,   'LineWidth', 1.1, 'DisplayName', 'i_a (A相)'); hold on;
    plot(t, log_iabc(:, 2), 'Color', c_green,  'LineWidth', 1.1, 'DisplayName', 'i_b (B相)');
    plot(t, log_iabc(:, 3), 'Color', c_purple, 'LineWidth', 1.1, 'DisplayName', 'i_c (C相)');
    style_single_ax(gca, '三相定子电流 (a-b-c)', 'Time (s)', 'Current (A)', [t(1), t(end)]);
    legend('Location', 'northeast');
    export_scope_png(fig, fullfile(result_dir, '03_三相定子电流.png'));

    % 04. d-q 轴电流
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    plot(t, log_idq(:, 1), '-',  'Color', c_blue,   'LineWidth', 1.3, 'DisplayName', 'i_d 实际'); hold on;
    plot(t, log_idq(:, 3), '--', 'Color', c_dark,   'LineWidth', 1.4, 'DisplayName', 'i_d^* 参考');
    plot(t, log_idq(:, 2), '-',  'Color', c_orange, 'LineWidth', 1.3, 'DisplayName', 'i_q 实际');
    plot(t, log_idq(:, 4), '--', 'Color', c_red,    'LineWidth', 1.4, 'DisplayName', 'i_q^* 参考');
    style_single_ax(gca, '同步旋转坐标系 d-q 轴电流', 'Time (s)', 'Current (A)', [t(1), t(end)]);
    legend('Location', 'northeast');
    export_scope_png(fig, fullfile(result_dir, '04_dq轴电流.png'));

    % 05. 直流母线电压
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    plot(t_vdc, log_vdc(:, 1), '-', 'Color', c_red, 'LineWidth', 1.8, 'DisplayName', '直流母线电压 V_{dc}');
    style_single_ax(gca, '直流母线电压波形', 'Time (s)', 'Voltage (V)', [t(1), t(end)]);
    ylim([min(log_vdc(:, 1)) - 2, max(log_vdc(:, 1)) + 2]);
    legend('Location', 'southwest');
    export_scope_png(fig, fullfile(result_dir, '05_直流母线电压.png'));

    % 06. 最优开关矢量序列
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    stairs(t_sw, log_sw(:, 4), 'Color', [0.12, 0.24, 0.58], 'LineWidth', 1.3, 'DisplayName', '最优矢量 V_0..V_7');
    if t(end) >= 0.85
        style_single_ax(gca, '最优开关矢量序列 (0.80~0.85 s 局部放大)', 'Time (s)', 'Vector Index (0..7)', [0.80, 0.85]);
    else
        style_single_ax(gca, '最优开关矢量序列', 'Time (s)', 'Vector Index (0..7)', [t(1), t(end)]);
    end
    yticks(0:7); ylim([-0.5, 7.5]);
    legend('Location', 'northeast');
    export_scope_png(fig, fullfile(result_dir, '06_最优开关矢量.png'));

    % 07. 共模电压
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    plot(t_pe, log_pe(:, 1), '-', 'Color', c_red, 'LineWidth', 1.0, 'DisplayName', '共模电压 V_{cm}');
    style_single_ax(gca, '逆变器共模电压 (CMV)', 'Time (s)', 'V_{cm} (V)', [t(1), t(end)]);
    legend('Location', 'northeast');
    export_scope_png(fig, fullfile(result_dir, '07_共模电压.png'));

    % 08. 逆变器总损耗
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    plot(t_pe, log_pe(:, 2), '-', 'Color', c_orange, 'LineWidth', 1.3, 'DisplayName', '逆变器总损耗 P_{loss}');
    style_single_ax(gca, '逆变器总损耗（导通 + 开关）', 'Time (s)', 'Power Loss (W)', [t(1), t(end)]);
    legend('Location', 'northeast');
    export_scope_png(fig, fullfile(result_dir, '08_逆变器总损耗.png'));

    % 09. 逆变器效率
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    plot(t_pe, log_pe(:, 3), '-', 'Color', c_green, 'LineWidth', 1.5, 'DisplayName', '逆变器效率 \eta');
    style_single_ax(gca, '逆变器电转换效率', 'Time (s)', 'Efficiency (%)', [t(1), t(end)]);
    ylim([0, 105]);
    legend('Location', 'southeast');
    export_scope_png(fig, fullfile(result_dir, '09_逆变器效率.png'));

    % 10. 平均开关频率
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    plot(t_pe, log_pe(:, 4) / 1000, '-', 'Color', c_blue, 'LineWidth', 1.5, 'DisplayName', '平均开关频率 f_{sw}');
    style_single_ax(gca, '逆变器平均开关频率', 'Time (s)', 'Switching Frequency (kHz)', [t(1), t(end)]);
    ylim([0, max(5, max(log_pe(:, 4) / 1000) * 1.25)]);
    legend('Location', 'northeast');
    export_scope_png(fig, fullfile(result_dir, '10_平均开关频率.png'));

    % 11. MPC 最小代价值
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos_single);
    plot(t_pe, log_pe(:, 5), '-', 'Color', c_purple, 'LineWidth', 1.3, 'DisplayName', '最小代价 J_{opt}');
    style_single_ax(gca, 'FCS-MPC 多目标最小代价值轨迹', 'Time (s)', 'Min Cost J_{opt}', [t(1), t(end)]);
    legend('Location', 'northeast');
    export_scope_png(fig, fullfile(result_dir, '11_MPC最小代价.png'));

    fprintf('所有示波器组合图与 11 张独立波形图已保存至: %s\n', result_dir);
end

function style_single_ax(ax, title_str, x_lbl, y_lbl, x_lim)
    grid(ax, 'on'); box(ax, 'on');
    ax.FontSize = 11; ax.LineWidth = 1.0;
    ax.GridLineStyle = ':'; ax.GridAlpha = 0.35;
    title(ax, title_str, 'FontSize', 13, 'FontWeight', 'bold');
    xlabel(ax, x_lbl, 'FontSize', 11, 'FontWeight', 'bold');
    ylabel(ax, y_lbl, 'FontSize', 11, 'FontWeight', 'bold');
    xlim(ax, x_lim);
end

function export_scope_png(fig, out_path)
    if exist('exportgraphics', 'file') == 2
        exportgraphics(fig, out_path, 'Resolution', 300);
    else
        print(fig, out_path, '-dpng', '-r300');
    end
    fprintf('  [已保存] %s\n', out_path);
    close(fig);
end

function rmappdata_safe(name)
    if isappdata(0, name)
        rmappdata(0, name);
    end
end
