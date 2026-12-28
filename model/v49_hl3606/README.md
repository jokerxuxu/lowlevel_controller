# V49 HL3606 物理肌腱

在仓库根目录使用已安装依赖的 Python 环境。可用 LOWLEVEL_PYTHON 指定解释器绝对路径。

```bash
./model/run.sh test
./model/run.sh v49 test
./model/run.sh v49 --angles '{"I_MCP":30}'
./model/run.sh v49-wrist --angles '{"wrist_flexion":5,"I_MCP":30}'
```

检查输出中的 target_takeup_mm。零位仅食指 MCP 弯曲 30° 时，I_T2 约为 +1.2843 mm（收线），旧模型约为 +2.4213 mm。两者不能共用未经验证的实机标定。活动腕版示例给出的是目标角，腕部没有独立驱动。

## 重建

运行 `python model/v49_hl3606/rebuild.py` 从 hand.xml 和 meshes 重新生成两个物理模型、配置及 channels.csv。source.urdf 仅供追溯。使用 HandSim.routed() 时，环境变量 LOWLEVEL_SIM_MODEL 可取 legacy、v49 或 v49-wrist。直接调用 HandSim 也可以传入对应的 profile 路径。

compatible 固定腕部，按旧顺序提供 20 个坐标，其中 T_CMC_sway 是锁定的空通道，只能输入零。routed 保留两轴腕关节及 19 个手部关节，无该空通道。两版四指侧摆轴按旧接口反向，角度范围沿用新版。腕部未主动稳定，张力可能使腕偏转，影响跟踪。

64 个 STL 中的十边形管截面取平均，按零位端点距离小于 0.01 mm 连接，简化阈值 0.04 mm。跨关节两端沿线各退让最多 8 mm，四指掌侧 MCP 最多 14 mm，形成可变直线段。1114 个 site 用于分段约束，无自动骨面绕行或接触，可能穿模。导向距离、被动弹簧、阻尼、零重力与 0–5 N 张力范围为仿真假设。24 个 motor 是独立张力通道，未模拟同轴双槽联动、摩擦、实际卷线和标定。

channels.csv 列出源网格与原始中心线长度。四指 T1/T2 为桡侧/尺侧，T3/T5 背侧分别止于近节/中节，T4 掌侧止于远节。拇指 T1/T4 为 CMC 掌侧/背侧，T2/T3 为 MCP 背侧/掌侧。拇指 IP 被动。旧 test_routed 的 test_moment_arms 要求 T5 跨 DIP，故 5 项通过 4 项。新测试检查实际终点。source.urdf 中含原始说明及 ORCA Hand 署名。

## 合并 Windows 实机修改

1. 确认 Windows 仓库的远程地址及分支。若同属 lowlevel_controller，在 Windows 独立分支保存代码。若来自独立 HL3606_24 仓库，按目录比较和迁移，避免覆盖整个项目。
2. 从 feature/v49-tendon 建立本地集成分支，再引入 Windows 代码。重点核对 GUI、协议、通道顺序和正负方向。单独备份本机标定及动作数据，勿将本地配置覆盖到仿真配置。
3. 重跑上面的测试并核对电机 ID、绳轮半径、零位和限位。仿真配置不提供实机下发授权。
