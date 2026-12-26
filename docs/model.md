# Hand 模型与控制接口

## 关节与肌腱

手指顺序为 I 食指、M 中指、R 无名指、L 小指、T 拇指。每根长指的关节依次为 MCP_sway、MCP、PIP、DIP，拇指为 CMC_sway、CMC、MCP、IP。输入为度，屈曲为正。张力以 N 表示，收绳量以 mm 表示，正值表示缩短。腱序在各指内从 T1 开始。

在仓库根目录激活虚拟环境后进入 HL3606_24/gui，可以直接调用 Python 接口。

```python
from hand_sim import HandSim

sim = HandSim.routed()
print(sim.controller.joints, sim.controller.tendons)
target = {"I_MCP": 20, "I_PIP": 30, "I_DIP": 15}
takeup = sim.controller.takeup(target)
for _ in range(50):
    obs = sim.step_angles(target)
print(obs["q_deg"], obs["ddq_rad_s2"], obs["tension_N"])
```

默认每次调用推进 20 个 1 ms 的积分步。未指定关节的目标为零。命令行另有 0.35 秒的线性过渡，直接调用 step_angles 时目标立即生效。

| 输入方式 | 接口 |
|---|---|
| 关节角字典 | `sim.step_angles(target)` |
| 24 路相对初始姿态的绝对收绳量 | `sim.step_takeup([takeup[t] for t in sim.controller.tendons])` |
| 24 路张力 | `sim.step_tension([0.0] * 24)` |

直接在 MuJoCo 中打开 XML 时，ctrl 输入为张力。Python 外环通过预载、单向线性弹簧和速度阻尼计算张力，默认限制在 0 至 5 N。该限制仅为仿真参数。无参数的 HandSim() 和 JointController() 保留旧四指配置。整手使用 HandSim.routed()。

## 重建模型

保存 [Blender 源模型](../model/hand.blend) 后在仓库根目录运行下列命令。开发时使用 Blender 5.3.1。

```bash
# Blender 已在 PATH 中时可以略过下一行
export BLENDER=/path/to/blender
./model/run.sh build
./model/run.sh test
```

保持 H 开头的骨段名称、08 Joint axes 集合及其对象属性。箭头的局部 Z 轴定义正转方向。肌腱需保持单段 POLY 曲线和 Hook 绑定。未绑定的点归属固定掌部。修改拓扑或更换骨段命名需同步修改生成器。导出时保存参考姿态，Blender 毫米坐标转换为 MJCF 米制坐标。

[joint_axes.csv](../model/joint_axes.csv) 是静态估计记录，[tendon_routes.csv](../model/tendon_routes.csv) 是 Blender 曲线控制点快照。构建时直接读取 Blender 场景，不会刷新这两个 CSV。关节附近的折线由解析绕行代替，因此仿真腱长可能不同于 CSV 中的折线长度。

## 参数迭代与验证

修改 [routed_profile.json](../HL3606_24/gui/routed_profile.json) 后运行 `./model/run.sh build --parameters-only`。该命令依赖已导出的 geometry.json 和 STL。joint_overrides 可按 I_MCP 等关节名覆盖 radius_mm、span、offset_mm、shape、mass_g、damping、stiffness。span 控制绕行体附近释放折线点的范围，以绕行半径的倍数表示。

长指 MCP 采用沿屈伸轴的圆柱近似，保留侧摆自由度。拇指 CMC 使用球体。重建过程中抽查 4000 对邻近姿态的腱长变化，用于发现绕行跳变。该检查无法证明全运动范围无碰撞。后续参数辨识应使用独立实测数据验证。
