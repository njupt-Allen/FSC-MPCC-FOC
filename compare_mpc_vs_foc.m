% =========================================================================
% compare_mpc_vs_foc.m
%
% FCS-MPC (pmsm_mpc_simulink.slx) vs 传统 FOC: PI+SVPWM (CLS.slx)
% 统一电机参数、统一三段测试工况、一键仿真与全维度性能量化对比脚本
%
% 用法：
%   compare_mpc_vs_foc             % 依次运行两套模型，输出对比表与 6 张高清对比图
%   compare_mpc_vs_foc('noshow')   % 静默模式（仅保存图片和表格，不弹窗）
% =========================================================================
function results = compare_mpc_vs_foc(mode)
    show_fig = ~(nargin >= 1 && strcmpi(mode, 'noshow'));

    root_dir = fileparts(mfilename('fullpath'));
    mpc_dir  = fullfile(root_dir, 'mpc');
    cls_dir  = fullfile(root_dir, 'foc');
    out_dir  = fullfile(root_dir, 'comparison_result');
    if ~exist(out_dir, 'dir')
        mkdir(out_dir);
    end

    addpath(mpc_dir);
    addpath(cls_dir);

    fprintf('=========================================================================\n');
    fprintf('  PMSM 控制性能对比: FCS-MPC (pmsm_mpc_simulink) vs FOC-PI+SVPWM (CLS)\n');
    fprintf('=========================================================================\n');

    %% 1. 加载统一参数（以 100 W SPMSM 与三段工况为基准）
    run_mpc_sim('init');
    evalin('base', 'clear foc'); % 确保 foc 按最新参数重新初始化，同时保留 run_mpc_sim 的 pmsm 与 cfg
    init_cls_params();
    pmsm = evalin('base', 'pmsm');
    cfg  = evalin('base', 'cfg');
    foc  = evalin('base', 'foc');
    mpc  = evalin('base', 'mpc');

    fprintf('[1/4] 统一基准参数已加载:\n');
    fprintf('      电机: Rs=%.2f Ohm, Ls=%.2f mH, psi_f=%.4f Wb, P=%d, J=%.1e, B=%.1e, Tcog=%.4f Nm\n', ...
        pmsm.Rs, pmsm.Ls*1e3, pmsm.psi_f, pmsm.P, pmsm.J, pmsm.B, pmsm.Tcog);
    fprintf('      工况: 0~%.2fs 斜坡至 %.0f RPM | %.1fs 突加 %.2f Nm | %.1f~%.1fs 母线 %.0fV->%.0fV\n', ...
        cfg.t_ramp, cfg.w_ref, cfg.t_load, cfg.T_load, cfg.t_sag, cfg.t_sag+cfg.d_sag, cfg.v_dc, cfg.v_dc-cfg.v_sag);
    fprintf('      控制: FCS-MPC (fs=%.0f kHz) | FOC-PI+SVPWM (fpwm=%.0f kHz, wc=%.0f Hz)\n\n', ...
        mpc.fs/1e3, foc.f_pwm/1e3, foc.wc/(2*pi));

    %% 2. 运行 FCS-MPC 模型 (pmsm_mpc_simulink.slx)
    fprintf('[2/4] 正在仿真 FCS-MPC 模型 (pmsm_mpc_simulink.slx)...\n');
    load_system(fullfile(mpc_dir, 'pmsm_mpc_simulink.slx'));
    setappdata(0, 'run_mpc_sim_script_mode', true);
    cleanupObj = onCleanup(@() rmappdata_safe('run_mpc_sim_script_mode'));
    tic;
    sim_mpc = sim('pmsm_mpc_simulink', 'ReturnWorkspaceOutputs', 'on');
    t_run_mpc = toc;
    clear cleanupObj;
    fprintf('      FCS-MPC 仿真完成，耗时 %.2f s\n', t_run_mpc);

    t_mpc      = sim_mpc.get('tout');
    mpc_speed  = sim_mpc.get('log_speed');   % [w_ref, w_m]
    mpc_torque = sim_mpc.get('log_torque');  % [T_e, T_load]
    mpc_iabc   = sim_mpc.get('log_iabc');    % [ia, ib, ic]
    mpc_idq    = sim_mpc.get('log_idq');     % [id, iq, id_ref, iq_ref]
    mpc_pe     = sim_mpc.get('log_pe');      % [v_cm, p_loss, eff, f_sw, j_opt]
    mpc_vdc    = sim_mpc.get('log_vdc');     % [v_dc]

    %% 3. 运行 FOC: PI + SVPWM 模型 (CLS.slx)
    fprintf('[3/4] 正在仿真 FOC (PI+SVPWM) 模型 (CLS.slx)...\n');
    load_system(fullfile(cls_dir, 'CLS.slx'));
    tic;
    sim_foc = sim('CLS', 'ReturnWorkspaceOutputs', 'on');
    t_run_foc = toc;
    fprintf('      FOC (CLS) 仿真完成，耗时 %.2f s\n\n', t_run_foc);

    foc_speed  = sim_foc.get('cls_speed');   % [w_ref, w_m]
    foc_torque = sim_foc.get('cls_torque');  % [T_e, T_load]
    foc_iabc   = sim_foc.get('cls_iabc');    % [ia, ib, ic]
    foc_idq    = sim_foc.get('cls_idq');     % [id, iq, id_ref, iq_ref]
    foc_vdc    = sim_foc.get('cls_vdc');     % [v_dc]
    t_foc      = linspace(0, cfg.T_end, size(foc_speed, 1))';

    % 统一重采样至 MPC 时间网格 t（二者均为 10 us，若长度不同则线性对齐）
    t = t_mpc;
    if length(t_foc) ~= length(t)
        foc_speed  = interp1(t_foc, foc_speed,  t, 'linear', 'extrap');
        foc_torque = interp1(t_foc, foc_torque, t, 'linear', 'extrap');
        foc_iabc   = interp1(t_foc, foc_iabc,   t, 'linear', 'extrap');
        foc_idq    = interp1(t_foc, foc_idq,    t, 'linear', 'extrap');
        foc_vdc    = interp1(t_foc, foc_vdc,    t, 'previous', 'extrap');
    end
    if size(mpc_vdc, 1) ~= length(t)
        mpc_vdc = interp1(linspace(0, t(end), size(mpc_vdc, 1))', mpc_vdc(:, 1), t, 'previous', 'extrap');
    else
        mpc_vdc = mpc_vdc(:, 1);
    end
    t_pe = linspace(0, t(end), size(mpc_pe, 1))';
    mpc_fsw = interp1(t_pe, mpc_pe(:, 4), t, 'linear', 'extrap');

    %% 4. 计算量化性能指标
    fprintf('[4/4] 正在计算量化性能指标并生成对比图...\n');
    M_mpc = calc_metrics(t, mpc_speed, mpc_torque, mpc_iabc, mpc_idq, pmsm, cfg, mean(mpc_fsw(t>=1.0 & t<=1.25))/1e3, t_run_mpc);
    M_foc = calc_metrics(t, foc_speed, foc_torque, foc_iabc, foc_idq, pmsm, cfg, foc.f_pwm/1e3, t_run_foc);

    print_and_save_table(M_mpc, M_foc, out_dir);

    %% 5. 绘制并导出高清对比图
    plot_comparisons(t, mpc_speed, mpc_torque, mpc_iabc, mpc_idq, mpc_vdc, ...
                        foc_speed, foc_torque, foc_iabc, foc_idq, foc_vdc, ...
                        M_mpc, M_foc, cfg, out_dir, show_fig);

    results.t     = t;
    results.M_mpc = M_mpc;
    results.M_foc = M_foc;
    results.out_dir = out_dir;

    fprintf('\n全部对比结果已保存至: %s\n', out_dir);
end

%% ========================================================================
%  量化指标计算函数
%  ========================================================================
function M = calc_metrics(t, spd, trq, iabc, idq, pmsm, cfg, fsw_khz, sim_time)
    w_ref = cfg.w_ref;
    w_m   = spd(:, 2);
    Te    = trq(:, 1);
    id    = idq(:, 1);
    iq    = idq(:, 2);

    % --- 1. 启动阶段 (0 ~ 0.50 s) ---
    idx_start = (t <= 0.50);
    w_max_start = max(w_m(idx_start));
    M.overshoot_rpm = max(0, w_max_start - w_ref);
    M.overshoot_pct = M.overshoot_rpm / w_ref * 100.0;

    % 调节时间：最后一次超出 ±1% 误差带 (1800 ± 18 RPM) 的时刻
    band = 0.01 * w_ref;
    t_s = t(idx_start);
    w_s = w_m(idx_start);
    out_idx = find(abs(w_s - w_ref) > band, 1, 'last');
    if isempty(out_idx)
        M.settling_time_s = 0;
    else
        M.settling_time_s = t_s(min(out_idx + 1, length(t_s)));
    end
    M.iq_peak_start = max(abs(iq(idx_start)));

    % --- 2. 空载稳态 (0.50 ~ 0.75 s) ---
    idx_ss = (t >= 0.50) & (t <= 0.75);
    M.ss_speed_mean = mean(w_m(idx_ss));
    M.ss_speed_err  = abs(M.ss_speed_mean - w_ref);
    M.ss_speed_std  = std(w_m(idx_ss));
    M.ss_te_p2p     = max(Te(idx_ss)) - min(Te(idx_ss));

    % --- 3. 突加负载抗扰 (t_load = 0.80 s) ---
    idx_dip = (t >= cfg.t_load) & (t <= cfg.t_load + 0.25);
    t_d = t(idx_dip);
    w_d = w_m(idx_dip);
    [w_min_dip, min_pos] = min(w_d);
    M.load_drop_rpm = max(0, w_ref - w_min_dip);
    M.load_drop_pct = M.load_drop_rpm / w_ref * 100.0;

    % 恢复时间：跌落最低点之后首次回到 ±10 RPM 内并保持
    rec_band = 10.0;
    w_after = w_d(min_pos:end);
    t_after = t_d(min_pos:end);
    out_rec = find(abs(w_after - w_ref) > rec_band, 1, 'last');
    if isempty(out_rec)
        M.load_rec_ms = 0;
    else
        M.load_rec_ms = (t_after(min(out_rec + 1, length(t_after))) - cfg.t_load) * 1e3;
    end

    % --- 4. 带载稳态 (1.00 ~ 1.25 s) ---
    idx_ld = (t >= 1.00) & (t <= 1.25);
    M.ld_te_mean = mean(Te(idx_ld));
    M.ld_te_p2p  = max(Te(idx_ld)) - min(Te(idx_ld));
    M.ld_te_std  = std(Te(idx_ld));
    M.ld_id_mean = mean(id(idx_ld));
    M.ld_id_std  = std(id(idx_ld));
    M.ld_iq_mean = mean(iq(idx_ld));
    M.ld_iq_std  = std(iq(idx_ld));

    % 带载稳态 A 相电流 THD (%)：选取整数个电周期做 FFT
    f_e = (w_ref / 60.0) * pmsm.P; % 1800/60 * 4 = 120 Hz 基波电频率
    dt  = t(2) - t(1);
    fs  = 1.0 / dt;
    n_cycles = 24; % 24 个电周期 = 0.20 s (1.02 ~ 1.22 s)
    N_fft = round((n_cycles / f_e) * fs);
    i_start = find(t >= 1.02, 1, 'first');
    ia_seg  = iabc(i_start : i_start + N_fft - 1, 1);
    ia_seg  = ia_seg - mean(ia_seg);
    Y = abs(fft(ia_seg)) / (N_fft / 2);
    Y = Y(1 : floor(N_fft/2) + 1);
    freqs = (0 : floor(N_fft/2))' * (fs / N_fft);

    % 基波 bin（对应 n_cycles + 1）
    [~, k1] = min(abs(freqs - f_e));
    fund_amp = Y(k1);
    % 计算 2次 ~ 50kHz 谐波总有效值（排除直流和基波邻域）
    harm_mask = (freqs >= 1.5 * f_e) & (freqs <= 25000);
    M.ia_thd_pct = sqrt(sum(Y(harm_mask).^2)) / max(fund_amp, 1e-6) * 100.0;
    M.fft_freqs  = freqs;
    M.fft_amp    = Y;
    M.fund_amp   = fund_amp;

    % --- 5. 母线电压跌落鲁棒性 (1.30 ~ 1.65 s, 24V -> 18V) ---
    idx_sag = (t >= cfg.t_sag) & (t <= cfg.t_sag + cfg.d_sag + 0.15);
    M.sag_speed_min  = min(w_m(idx_sag));
    M.sag_drop_rpm   = max(0, w_ref - M.sag_speed_min);
    M.sag_drop_pct   = M.sag_drop_rpm / w_ref * 100.0;
    M.sag_speed_max  = max(w_m(idx_sag));
    M.sag_ov_rpm     = max(0, M.sag_speed_max - w_ref);

    % --- 6. 开关与仿真耗时 ---
    M.fsw_khz  = fsw_khz;
    M.sim_time = sim_time;
end

%% ========================================================================
%  打印并保存量化指标对比表 (TXT + CSV)
%  ========================================================================
function print_and_save_table(Mp, Mf, out_dir)
    rows = {
        '启动超调量 (RPM)',                Mp.overshoot_rpm,  Mf.overshoot_rpm,  '%.2f'
        '启动超调百分比 (%)',              Mp.overshoot_pct,  Mf.overshoot_pct,  '%.2f'
        '启动调节时间 ±1% (s)',            Mp.settling_time_s,Mf.settling_time_s,'%.4f'
        '启动峰值 iq (A)',                 Mp.iq_peak_start,  Mf.iq_peak_start,  '%.2f'
        '空载稳态转速均值 (RPM)',          Mp.ss_speed_mean,  Mf.ss_speed_mean,  '%.2f'
        '空载稳态转速波动 std (RPM)',      Mp.ss_speed_std,   Mf.ss_speed_std,   '%.3f'
        '空载转矩脉动 p2p (N*m)',          Mp.ss_te_p2p,      Mf.ss_te_p2p,      '%.4f'
        '突加负载最大转速跌落 (RPM)',      Mp.load_drop_rpm,  Mf.load_drop_rpm,  '%.2f'
        '突加负载转速跌落百分比 (%)',      Mp.load_drop_pct,  Mf.load_drop_pct,  '%.2f'
        '突加负载恢复时间 ±10RPM (ms)',    Mp.load_rec_ms,    Mf.load_rec_ms,    '%.1f'
        '带载稳态转矩均值 (N*m)',          Mp.ld_te_mean,     Mf.ld_te_mean,     '%.4f'
        '带载转矩脉动 p2p (N*m)',          Mp.ld_te_p2p,      Mf.ld_te_p2p,      '%.4f'
        '带载转矩脉动 std (N*m)',          Mp.ld_te_std,      Mf.ld_te_std,      '%.4f'
        '带载 d 轴电流波动 std (A)',       Mp.ld_id_std,      Mf.ld_id_std,      '%.4f'
        '带载 q 轴电流波动 std (A)',       Mp.ld_iq_std,      Mf.ld_iq_std,      '%.4f'
        '带载 A 相电流 THD (%)',           Mp.ia_thd_pct,     Mf.ia_thd_pct,     '%.2f'
        '母线跌落最大转速跌落 (RPM)',      Mp.sag_drop_rpm,   Mf.sag_drop_rpm,   '%.2f'
        '母线跌落恢复超调 (RPM)',          Mp.sag_ov_rpm,     Mf.sag_ov_rpm,     '%.2f'
        '等效/固定开关频率 (kHz)',         Mp.fsw_khz,        Mf.fsw_khz,        '%.2f'
        '2.0s 仿真耗时 (s)',               Mp.sim_time,       Mf.sim_time,       '%.2f'
    };

    header = sprintf('\n%-32s | %14s | %14s\n%s', ...
        '性能指标 (Metric)', 'FCS-MPC', 'FOC (PI+SVPWM)', repmat('-', 1, 68));
    fprintf('%s\n', header);

    txt_path = fullfile(out_dir, 'comparison_summary.txt');
    csv_path = fullfile(out_dir, 'comparison_metrics.csv');
    fid_txt = fopen(txt_path, 'w');
    fid_csv = fopen(csv_path, 'w');
    fprintf(fid_txt, '%s\n', header);
    fprintf(fid_csv, 'Metric,FCS-MPC,FOC_PI_SVPWM\n');

    for i = 1:size(rows, 1)
        fmt = rows{i, 4};
        s1  = sprintf(fmt, rows{i, 2});
        s2  = sprintf(fmt, rows{i, 3});
        line_str = sprintf('%-32s | %14s | %14s', rows{i, 1}, s1, s2);
        fprintf('%s\n', line_str);
        fprintf(fid_txt, '%s\n', line_str);
        fprintf(fid_csv, '"%s",%s,%s\n', rows{i, 1}, s1, s2);
    end
    fprintf('%s\n', repmat('-', 1, 68));
    fprintf(fid_txt, '%s\n', repmat('-', 1, 68));
    fclose(fid_txt);
    fclose(fid_csv);
end

%% ========================================================================
%  绘制 6 张高清叠加对比图
%  ========================================================================
function plot_comparisons(t, mpc_spd, mpc_trq, mpc_iabc, mpc_idq, mpc_vdc, ...
                             foc_spd, foc_trq, foc_iabc, foc_idq, foc_vdc, ...
                             Mp, Mf, cfg, out_dir, show_fig)
    c_mpc = [0.00, 0.45, 0.74]; % 蓝：FCS-MPC
    c_foc = [0.85, 0.33, 0.10]; % 橙红：FOC (PI+SVPWM)
    c_ref = [0.15, 0.15, 0.15]; % 深灰虚线：参考值

    % --- 图 1：转速全过程与三阶段局部放大对比 ---
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 60, 1120, 700]);
    subplot(2, 2, 1);
    plot(t, mpc_spd(:,1), '--', 'Color', c_ref, 'LineWidth', 1.4, 'DisplayName', '参考转速 \omega_{ref}'); hold on;
    plot(t, mpc_spd(:,2), '-',  'Color', c_mpc, 'LineWidth', 1.5, 'DisplayName', 'FCS-MPC');
    plot(t, foc_spd(:,2), '-',  'Color', c_foc, 'LineWidth', 1.4, 'DisplayName', 'FOC (PI+SVPWM)');
    style_ax(gca, '全过程转速跟踪对比', 'Time (s)', 'Speed (RPM)', [0, cfg.T_end]);
    legend('Location', 'southeast');

    subplot(2, 2, 2);
    plot(t, mpc_spd(:,1), '--', 'Color', c_ref, 'LineWidth', 1.4, 'DisplayName', '参考'); hold on;
    plot(t, mpc_spd(:,2), '-',  'Color', c_mpc, 'LineWidth', 1.6, 'DisplayName', sprintf('FCS-MPC (超调 %.2f%%)', Mp.overshoot_pct));
    plot(t, foc_spd(:,2), '-',  'Color', c_foc, 'LineWidth', 1.5, 'DisplayName', sprintf('FOC (超调 %.2f%%)', Mf.overshoot_pct));
    style_ax(gca, '局部放大 1：软启动响应 (0~0.40 s)', 'Time (s)', 'Speed (RPM)', [0, 0.40]);
    legend('Location', 'southeast');

    subplot(2, 2, 3);
    plot(t, mpc_spd(:,1), '--', 'Color', c_ref, 'LineWidth', 1.3, 'DisplayName', '参考'); hold on;
    plot(t, mpc_spd(:,2), '-',  'Color', c_mpc, 'LineWidth', 1.6, 'DisplayName', sprintf('FCS-MPC (跌落 %.1f RPM)', Mp.load_drop_rpm));
    plot(t, foc_spd(:,2), '-',  'Color', c_foc, 'LineWidth', 1.5, 'DisplayName', sprintf('FOC (跌落 %.1f RPM)', Mf.load_drop_rpm));
    style_ax(gca, '局部放大 2：0.8 s 突加 0.10 N\cdotm 负载抗扰', 'Time (s)', 'Speed (RPM)', [0.78, 1.05]);
    legend('Location', 'southeast');

    subplot(2, 2, 4);
    plot(t, mpc_spd(:,1), '--', 'Color', c_ref, 'LineWidth', 1.3, 'DisplayName', '参考'); hold on;
    plot(t, mpc_spd(:,2), '-',  'Color', c_mpc, 'LineWidth', 1.6, 'DisplayName', sprintf('FCS-MPC (跌落 %.1f RPM)', Mp.sag_drop_rpm));
    plot(t, foc_spd(:,2), '-',  'Color', c_foc, 'LineWidth', 1.5, 'DisplayName', sprintf('FOC (跌落 %.1f RPM)', Mf.sag_drop_rpm));
    style_ax(gca, '局部放大 3：1.3~1.6 s 母线电压跌落 (24V\rightarrow18V)', 'Time (s)', 'Speed (RPM)', [1.25, 1.80]);
    legend('Location', 'southwest');
    export_png(fig, fullfile(out_dir, '01_compare_speed.png'));

    % --- 图 2：电磁转矩对比与带载稳态局部放大 ---
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 60, 1080, 620]);
    subplot(2, 1, 1);
    plot(t, mpc_trq(:,1), '-',  'Color', [c_mpc, 0.85], 'LineWidth', 1.0, 'DisplayName', 'FCS-MPC T_e'); hold on;
    plot(t, foc_trq(:,1), '-',  'Color', [c_foc, 0.85], 'LineWidth', 1.0, 'DisplayName', 'FOC (PI+SVPWM) T_e');
    plot(t, mpc_trq(:,2), '--', 'Color', c_ref, 'LineWidth', 1.5, 'DisplayName', '负载转矩 T_L');
    style_ax(gca, '全过程电磁转矩对比', 'Time (s)', 'Torque (N\cdotm)', [0, cfg.T_end]);
    legend('Location', 'northeast');

    subplot(2, 1, 2);
    plot(t, mpc_trq(:,1), '-',  'Color', c_mpc, 'LineWidth', 1.3, 'DisplayName', sprintf('FCS-MPC (p2p=%.4f, std=%.4f N\\cdotm)', Mp.ld_te_p2p, Mp.ld_te_std)); hold on;
    plot(t, foc_trq(:,1), '-',  'Color', c_foc, 'LineWidth', 1.3, 'DisplayName', sprintf('FOC (p2p=%.4f, std=%.4f N\\cdotm)', Mf.ld_te_p2p, Mf.ld_te_std));
    plot(t, mpc_trq(:,2), '--', 'Color', c_ref, 'LineWidth', 1.4, 'DisplayName', 'T_L = 0.10 N\cdotm');
    style_ax(gca, '带载稳态电磁转矩脉动放大 (1.05~1.10 s)', 'Time (s)', 'Torque (N\cdotm)', [1.05, 1.10]);
    legend('Location', 'northeast');
    export_png(fig, fullfile(out_dir, '02_compare_torque.png'));

    % --- 图 3：d-q 轴电流跟踪对比 ---
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 60, 1120, 700]);
    subplot(2, 2, 1);
    plot(t, mpc_idq(:,1), '-', 'Color', c_mpc, 'LineWidth', 1.0, 'DisplayName', sprintf('FCS-MPC i_d (std=%.3f A)', Mp.ld_id_std)); hold on;
    plot(t, foc_idq(:,1), '-', 'Color', c_foc, 'LineWidth', 1.0, 'DisplayName', sprintf('FOC i_d (std=%.3f A)', Mf.ld_id_std));
    plot(t, mpc_idq(:,3), '--', 'Color', c_ref, 'LineWidth', 1.3, 'DisplayName', 'i_d^* = 0');
    style_ax(gca, 'd 轴电流跟踪对比 (全程)', 'Time (s)', 'i_d (A)', [0, cfg.T_end]);
    legend('Location', 'northeast');

    subplot(2, 2, 2);
    plot(t, mpc_idq(:,2), '-', 'Color', c_mpc, 'LineWidth', 1.0, 'DisplayName', sprintf('FCS-MPC i_q (std=%.3f A)', Mp.ld_iq_std)); hold on;
    plot(t, foc_idq(:,2), '-', 'Color', c_foc, 'LineWidth', 1.0, 'DisplayName', sprintf('FOC i_q (std=%.3f A)', Mf.ld_iq_std));
    style_ax(gca, 'q 轴电流跟踪对比 (全程)', 'Time (s)', 'i_q (A)', [0, cfg.T_end]);
    legend('Location', 'northeast');

    subplot(2, 2, 3);
    plot(t, mpc_idq(:,1), '-', 'Color', c_mpc, 'LineWidth', 1.3, 'DisplayName', 'FCS-MPC i_d'); hold on;
    plot(t, foc_idq(:,1), '-', 'Color', c_foc, 'LineWidth', 1.3, 'DisplayName', 'FOC i_d');
    plot(t, mpc_idq(:,3), '--', 'Color', c_ref, 'LineWidth', 1.2, 'DisplayName', 'i_d^* = 0');
    style_ax(gca, '突加负载期间 i_d 抗耦合放大 (0.79~0.88 s)', 'Time (s)', 'i_d (A)', [0.79, 0.88]);
    legend('Location', 'northeast');

    subplot(2, 2, 4);
    plot(t, mpc_idq(:,2), '-',  'Color', c_mpc, 'LineWidth', 1.4, 'DisplayName', 'FCS-MPC i_q'); hold on;
    plot(t, foc_idq(:,2), '-',  'Color', c_foc, 'LineWidth', 1.4, 'DisplayName', 'FOC i_q');
    plot(t, mpc_idq(:,4), '--', 'Color', [0.00, 0.30, 0.55], 'LineWidth', 1.1, 'DisplayName', 'FCS-MPC i_q^*');
    plot(t, foc_idq(:,4), ':',  'Color', [0.65, 0.15, 0.05], 'LineWidth', 1.2, 'DisplayName', 'FOC i_q^*');
    style_ax(gca, '突加负载期间 i_q 动态响应放大 (0.79~0.88 s)', 'Time (s)', 'i_q (A)', [0.79, 0.88]);
    legend('Location', 'southeast');
    export_png(fig, fullfile(out_dir, '03_compare_idq.png'));

    % --- 图 4：带载稳态相电流波形与 FFT 谐波/THD 对比 ---
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 60, 1080, 620]);
    subplot(2, 1, 1);
    plot(t, mpc_iabc(:,1), '-', 'Color', c_mpc, 'LineWidth', 1.4, 'DisplayName', sprintf('FCS-MPC i_a (THD = %.2f%%)', Mp.ia_thd_pct)); hold on;
    plot(t, foc_iabc(:,1), '-', 'Color', c_foc, 'LineWidth', 1.4, 'DisplayName', sprintf('FOC i_a (THD = %.2f%%)', Mf.ia_thd_pct));
    style_ax(gca, '带载稳态 A 相定子电流波形对比 (1.05~1.08 s, 基波 120 Hz)', 'Time (s)', 'i_a (A)', [1.05, 1.08]);
    legend('Location', 'northeast');

    subplot(2, 1, 2);
    f_lim = 12000;
    idx_fm = (Mp.fft_freqs <= f_lim);
    idx_ff = (Mf.fft_freqs <= f_lim);
    plot(Mp.fft_freqs(idx_fm)/1e3, Mp.fft_amp(idx_fm)/Mp.fund_amp*100, '-', 'Color', c_mpc, 'LineWidth', 1.2, ...
        'DisplayName', sprintf('FCS-MPC (THD=%.2f%%, 宽带分布频谱)', Mp.ia_thd_pct)); hold on;
    plot(Mf.fft_freqs(idx_ff)/1e3, Mf.fft_amp(idx_ff)/Mf.fund_amp*100, '-', 'Color', c_foc, 'LineWidth', 1.2, ...
        'DisplayName', sprintf('FOC-SVPWM (THD=%.2f%%, 10kHz 载波边带)', Mf.ia_thd_pct));
    style_ax(gca, '带载稳态 A 相电流谐波频谱 (相对基波幅值 %)', 'Frequency (kHz)', 'Harmonic / Fund (%)', [0, f_lim/1e3]);
    ylim([0, 15]);
    legend('Location', 'northeast');
    export_png(fig, fullfile(out_dir, '04_compare_iabc_thd.png'));

    % --- 图 5：母线电压跌落鲁棒性联合对比 ---
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80, 60, 1040, 720]);
    subplot(3, 1, 1);
    plot(t, mpc_vdc, '-', 'Color', c_ref, 'LineWidth', 1.8, 'DisplayName', '直流母线电压 V_{dc}');
    style_ax(gca, '直流母线电压跌落工况 (1.3~1.6 s: 24 V \rightarrow 18 V)', 'Time (s)', 'V_{dc} (V)', [1.25, 1.80]);
    ylim([16, 26]); legend('Location', 'southwest');

    subplot(3, 1, 2);
    plot(t, mpc_spd(:,1), '--', 'Color', c_ref, 'LineWidth', 1.2, 'DisplayName', '参考'); hold on;
    plot(t, mpc_spd(:,2), '-',  'Color', c_mpc, 'LineWidth', 1.6, 'DisplayName', sprintf('FCS-MPC (最大跌落 %.1f RPM)', Mp.sag_drop_rpm));
    plot(t, foc_spd(:,2), '-',  'Color', c_foc, 'LineWidth', 1.5, 'DisplayName', sprintf('FOC (最大跌落 %.1f RPM)', Mf.sag_drop_rpm));
    style_ax(gca, '母线跌落期间转速保持能力对比', 'Time (s)', 'Speed (RPM)', [1.25, 1.80]);
    legend('Location', 'southwest');

    subplot(3, 1, 3);
    plot(t, mpc_idq(:,2), '-', 'Color', c_mpc, 'LineWidth', 1.3, 'DisplayName', 'FCS-MPC i_q'); hold on;
    plot(t, foc_idq(:,2), '-', 'Color', c_foc, 'LineWidth', 1.3, 'DisplayName', 'FOC i_q');
    style_ax(gca, '母线跌落期间 q 轴电流对比', 'Time (s)', 'i_q (A)', [1.25, 1.80]);
    legend('Location', 'northeast');
    export_png(fig, fullfile(out_dir, '05_compare_vdc_sag.png'));

    % --- 图 6：2x3 综合性能总览对比图 ---
    vis_str = 'off';
    if show_fig, vis_str = 'on'; end
    fig = figure('Name', 'FCS-MPC vs FOC (PI+SVPWM) 性能对比总览', 'Visible', vis_str, 'Color', 'w', 'Position', [60, 50, 1280, 740]);

    subplot(2, 3, 1);
    plot(t, mpc_spd(:,1), '--', 'Color', c_ref, 'LineWidth', 1.2); hold on;
    plot(t, mpc_spd(:,2), '-',  'Color', c_mpc, 'LineWidth', 1.4);
    plot(t, foc_spd(:,2), '-',  'Color', c_foc, 'LineWidth', 1.3);
    style_ax(gca, '全过程转速跟踪', 'Time (s)', 'RPM', [0, cfg.T_end]);
    legend('\omega_{ref}', 'FCS-MPC', 'FOC', 'Location', 'southeast');

    subplot(2, 3, 2);
    plot(t, mpc_spd(:,1), '--', 'Color', c_ref, 'LineWidth', 1.2); hold on;
    plot(t, mpc_spd(:,2), '-',  'Color', c_mpc, 'LineWidth', 1.5);
    plot(t, foc_spd(:,2), '-',  'Color', c_foc, 'LineWidth', 1.4);
    style_ax(gca, '突加负载转速抗扰 (0.78~1.05 s)', 'Time (s)', 'RPM', [0.78, 1.05]);
    legend('\omega_{ref}', 'FCS-MPC', 'FOC', 'Location', 'southeast');

    subplot(2, 3, 3);
    plot(t, mpc_spd(:,1), '--', 'Color', c_ref, 'LineWidth', 1.2); hold on;
    plot(t, mpc_spd(:,2), '-',  'Color', c_mpc, 'LineWidth', 1.5);
    plot(t, foc_spd(:,2), '-',  'Color', c_foc, 'LineWidth', 1.4);
    style_ax(gca, '母线跌落鲁棒性 (1.25~1.80 s)', 'Time (s)', 'RPM', [1.25, 1.80]);
    legend('\omega_{ref}', 'FCS-MPC', 'FOC', 'Location', 'southwest');

    subplot(2, 3, 4);
    plot(t, mpc_trq(:,1), '-',  'Color', c_mpc, 'LineWidth', 1.2); hold on;
    plot(t, foc_trq(:,1), '-',  'Color', c_foc, 'LineWidth', 1.2);
    plot(t, mpc_trq(:,2), '--', 'Color', c_ref, 'LineWidth', 1.3);
    style_ax(gca, '带载转矩脉动 (1.05~1.10 s)', 'Time (s)', 'N\cdotm', [1.05, 1.10]);
    legend('FCS-MPC', 'FOC', 'T_L', 'Location', 'northeast');

    subplot(2, 3, 5);
    plot(t, mpc_idq(:,2), '-', 'Color', c_mpc, 'LineWidth', 1.3); hold on;
    plot(t, foc_idq(:,2), '-', 'Color', c_foc, 'LineWidth', 1.3);
    style_ax(gca, '突加负载 i_q 响应 (0.79~0.88 s)', 'Time (s)', 'i_q (A)', [0.79, 0.88]);
    legend('FCS-MPC', 'FOC', 'Location', 'southeast');

    subplot(2, 3, 6);
    plot(t, mpc_iabc(:,1), '-', 'Color', c_mpc, 'LineWidth', 1.3); hold on;
    plot(t, foc_iabc(:,1), '-', 'Color', c_foc, 'LineWidth', 1.3);
    style_ax(gca, sprintf('A 相电流 (THD: MPC %.1f%% vs FOC %.1f%%)', Mp.ia_thd_pct, Mf.ia_thd_pct), 'Time (s)', 'i_a (A)', [1.05, 1.08]);
    legend('FCS-MPC', 'FOC', 'Location', 'northeast');

    if exist('exportgraphics', 'file') == 2
        exportgraphics(fig, fullfile(out_dir, '06_compare_overview.png'), 'Resolution', 300);
    else
        print(fig, fullfile(out_dir, '06_compare_overview.png'), '-dpng', '-r300');
    end
    fprintf('  [已保存] %s\n', fullfile(out_dir, '06_compare_overview.png'));
    if ~show_fig
        close(fig);
    end
end

function style_ax(ax, t_str, x_lbl, y_lbl, x_lim)
    grid(ax, 'on'); box(ax, 'on');
    ax.FontSize = 10; ax.LineWidth = 0.9;
    ax.GridLineStyle = ':'; ax.GridAlpha = 0.35;
    title(ax, t_str, 'FontSize', 11, 'FontWeight', 'bold');
    xlabel(ax, x_lbl, 'FontSize', 10);
    ylabel(ax, y_lbl, 'FontSize', 10);
    xlim(ax, x_lim);
end

function export_png(fig, path_str)
    if exist('exportgraphics', 'file') == 2
        exportgraphics(fig, path_str, 'Resolution', 300);
    else
        print(fig, path_str, '-dpng', '-r300');
    end
    fprintf('  [已保存] %s\n', path_str);
    close(fig);
end

function rmappdata_safe(name)
    if isappdata(0, name)
        rmappdata(0, name);
    end
end
