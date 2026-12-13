# PMSM FCS-MPC 与传统 FOC (PI+SVPWM) 性能对比仿真工程

本文件夹已将两套 Simulink 仿真模型、参数初始化脚本、一键对比脚本及论文级实验报告完整打包，全部路径均采用**相对路径**，可直接整体移动或拷贝到其他电脑运行。

## 目录结构

```text
pmsm_mpc_vs_foc_comparison/
├── compare_mpc_vs_foc.m                  # 一键性能对比主脚本（已改为相对路径）
├── README.md                             # 本说明文档
├── mpc/                                  # FCS-MPC 仿真模型（20 kHz）
│   ├── pmsm_mpc_simulink.slx
│   ├── run_mpc_sim.m
│   ├── sfun_mpc_controller.c / .mexw64
│   └── sfun_pmsm_plant.c / .mexw64
├── foc/                                  # 传统 FOC: PI+SVPWM 仿真模型（10 kHz）
│   ├── CLS.slx                           # 统一参数与工况后的对比版模型
│   ├── CLS_backup.slx                    # 原始未修改模型备份
│   └── init_cls_params.m                 # CLS 参数自动初始化脚本
└── comparison_result/                    # 实验结果与报告
    ├── PMSM_FCS_MPC_vs_FOC_实验报告.html  # 独立自包含学术论文格式 HTML 报告（可直接打印/导 PDF）
    ├── 实验汇报_FCS-MPC与FOC性能对比.md   # Markdown 版实验汇报
    ├── comparison_summary.txt            # 量化指标对比汇总表
    ├── comparison_metrics.csv            # CSV 格式指标数据
    └── 01_compare_*.png ~ 06_compare_*.png
```

## 快速使用

1. **一键运行完整对比**（在 MATLAB 中将当前目录切换到本文件夹）：
   ```matlab
   compare_mpc_vs_foc
   ```
   将自动依次运行 `mpc/pmsm_mpc_simulink.slx` 与 `foc/CLS.slx`，并在 `comparison_result/` 更新全部 6 张对比图和量化指标表。

2. **单独打开某个模型**：
   - 双击 `mpc/pmsm_mpc_simulink.slx` 或 `foc/CLS.slx` 即可自动触发 `PreLoadFcn` 加载全部所需参数，直接点击 Simulink 运行按钮即可仿真。

3. **查看论文级实验报告**：
   - 浏览器直接双击打开 `comparison_result/PMSM_FCS_MPC_vs_FOC_实验报告.html`，点击右上角按钮或按 `Ctrl+P` 可直接导出 A4 PDF。
