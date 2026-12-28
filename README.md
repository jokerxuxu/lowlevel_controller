# lowlevel

腱驱动灵巧手的几何建模、前向动力学与底层控制工具。输入关节角，计算 24 路收绳量，再用 MuJoCo 求解肌腱张力驱动下的关节运动。

![左侧为灵巧手与电机架，右侧为指定屈曲姿态。两图均由仓库内的 MJCF 渲染](docs/hand.png)

默认模型 V1 包含 20 个关节自由度、24 条空间肌腱和 15 处关节绕行几何。四根长指各 5 条肌腱，拇指 4 条。上图是目标姿态预览，实际仿真结果取决于张力、惯量和关节约束。

## 快速运行

仓库包含可直接加载的 [MJCF](model/mjcf/hand.xml) 及同目录网格。离线仿真无需 Blender、串口或固件。开发环境为 Linux、Python 3.12 和 MuJoCo 4.1.0。图形窗口还需要 Tk 和 OpenGL 桌面环境。

在仓库根目录执行以下命令。

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
./model/run.sh test
./model/run.sh --angles '{"I_MCP":20,"I_PIP":30,"I_DIP":15}' --seconds 1
```

最后一条命令从零位启动，输出目标角、仿真角、目标收绳量和张力。也可以直接运行 `python HL3606_24/gui/routed_control.py`。

| 任务 | 命令 |
|---|---|
| 离线动力学面板 | `./model/run.sh V1 panel` |
| 交互式 MuJoCo 视窗 | `./model/run.sh --viewer` |
| 保存时间、关节角和张力 | `./model/run.sh --seconds 2 --log motion.csv` |
| 启动包含串口功能的上位机 | `./model/run.sh gui` |
| 修改参数后重新编译 | `./model/run.sh build --parameters-only` |
| 修改 Blender 后完整重建 | `./model/run.sh build` |

## V1 和 V2 离线模型

V1 为原模型（默认），V2 为 V49 HL3606 固定腕版，V2-wrist 为同一代活动腕版。旧命令 v49 和 v49-wrist 仍可用。以下选择只对本次启动有效，不修改串口配置或固件。

```bash
./model/run.sh V2 panel
./model/run.sh V2 --angles '{"I_MCP":30}' --seconds 1
./model/run.sh V2-wrist --viewer
./model/run.sh V2 test
```

固定腕版保留 20 个输入位置，拇指侧摆只能填 0。活动腕版有 21 个关节，仅使用命令行或 MuJoCo 视窗。详见 [V49 走线、测试及 Windows 合并说明](model/v49_hl3606/README.md)。

## 控制流程

1. 在「目标关节角」设置姿态。预览通过 MuJoCo 的位置计算得到每根腱相对零位的收绳量。
2. 在「关节动力学」选择「读取目标关节角并计算」。程序将目标腱长转换为单向张力，积分 1 秒，显示仿真姿态和关节误差。
3. 对比目标和仿真结果。PIP 与 DIP 共用远端肌腱，独立指定的角度可能无法同时实现。

**实物控制仍需单独标定。** 仿真参数只用于无负载验证。模型采用固定腕部、零重力和等效关节弹簧，未启用物体接触，未辨识摩擦、预紧和电机响应。旧硬件下发接口保留独立的模型校验，发布配置不含电机映射、已验证摘要或个人动作记录。

## 项目入口

| 路径 | 用途 |
|---|---|
| [hand.blend](model/hand.blend) | 可编辑骨段、关节轴和预期腱路 |
| [MJCF 模型目录](model/mjcf) | 整手 XML、STL 和导出的几何数据 |
| [仿真参数](HL3606_24/gui/routed_profile.json) | 关节范围、质量、绕行体与肌腱参数 |
| [模型生成器](HL3606_24/gui/build_routed.py) | 从 Blender 导出数据构建 MJCF |
| [控制器](HL3606_24/gui/joint_controller.py) · [前向仿真](HL3606_24/gui/hand_sim.py) | 运动学计算与三种动力学输入接口 |
| [使用与建模说明](docs/model.md) | 坐标、单位、重建和验证 |
| [硬件说明](HL3606_24/README.md) | XIAO ESP32-S3 固件、总线接线与舵机调试 |

建模思路参考 [MuJoCo](https://mujoco.readthedocs.io/en/stable/XMLreference.html#tendon-spatial)、[MyoSuite](https://github.com/MyoHub/myosuite) 和 [MyoConverter 的肌肉路径优化](https://myoconverter.readthedocs.io/en/latest/step2.html)。当前实现以几何估计初始化，尚未执行基于实测数据的参数优化。
