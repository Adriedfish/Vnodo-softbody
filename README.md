# Vnodo · 0.72beta

**给 Minecraft 里的 Vettura T15 皮卡加上软体碰撞。**

同一辆皮卡，以相同速度撞上一堵墙。正面撞上去，观察保险杠和机盖怎样向后压缩。再让左前角先接触墙面，看看两侧翼子板的折痕有什么不同。把车倒出来，碰撞留下的凹陷依然看得见。

Vnodo 用节点和连接梁模拟车身。撞击会改变梁的长度，部分连接可能断裂。零件只要还连着主体，就可能继续挂在车上。连接完全断开后，Vnodo 会按脱离的结构单独计算运动。

[下载与更新](https://github.com/Adriedfish/Vnodo-softbody/releases) · [反馈问题](https://github.com/Adriedfish/Vnodo-softbody/issues)

## 安装

| 项目 | 版本 |
| --- | --- |
| Minecraft Java 版 | 1.20.1 |
| Forge / Java | 47.x / 17 |
| [Vettura](https://www.curseforge.com/minecraft/mc-mods/vettura) | **仅限 Forge 1.2.9** |
| [Vextris](https://www.curseforge.com/minecraft/mc-mods/vextris) | 推荐 0.1.6 |

备份存档后，将两个前置模组和 `vnodo-0.72beta.jar` 放进同一实例的 `mods` 文件夹。只保留一个 Vnodo 版本。首次体验建议使用单人测试世界。

## 第一次试车

生成一辆 T15 皮卡，在平直路段留出加速距离。打开 Vettura 设置页顶部的 Vnodo 入口，可选择软、默认和硬三种预设，调整各区域参数，也可关闭调试信息。碰撞箱细分可选 500、250 和 125 毫米，建议先用默认的 250 毫米。

想对比损伤，可以用两辆新车分别做正碰和偏撞。记录车速、预设和撞击角度，等几秒再看车身回弹后留下的形状。

## 测试版须知

0.72beta 还没有完成完整的游戏内验收。目前大部分修复是在无头测试里核对的，不能当成已经全部实机通过。修车后可能出现外观和碰撞范围不一致。高速碰撞可能出现短时卡顿。调试信息默认开启，可在 Vnodo 设置中关闭。初次撞击时的掉件接管和多人同步仍需实机验证。遇到异常请附上前置版本、车速、预设、地形及复现步骤，日志请先去掉私人信息。

Vnodo 是面向 Vettura 的独立附属模组，前置模组由 Antaurora 制作，需单独安装。

## 开发者构建

使用 JDK 17，将 `vettura-forge-1.20.1-1.2.9.jar` 和 `vextris-forge-1.20.1-0.1.6.jar` 放入 libs 目录。在对应的 0.72beta 源码目录执行 `./gradlew jar`，Windows 使用 `gradlew.bat jar`。成品位于 build/libs。

## 许可与版权（不得删除）

CC BY-NC-SA 4.0。允许免费使用、学习、修改、二次开发、收录进免费整合包；二次分发必须署名并说明改动，衍生作品沿用同一协议；禁止商用与付费整合包；禁止植入恶意代码。详见 `LICENSE.txt`。

**版权与署名（不得删除）**：再分发、整合包、镜像、分支和衍生版本必须保留本 README 的版权与署名段落、`LICENSE.txt` 和 `COPYRIGHT-NOTICE.txt`；不得删除、隐藏、替换或剥离这些文件及署名。删除版权说明视为违反署名要求。

## 致谢

- [Vettura](https://www.curseforge.com/minecraft/mc-mods/vettura) 与 [Vextris](https://www.curseforge.com/minecraft/mc-mods/vextris)，作者 Antaurora。本模组是它们之上的第三方附属，不包含它们的任何代码或资源。

### 功能与格式参考

以下项目用于功能对标、格式研究或工具链参考；当前版本未直接包含其源代码。实际引入的第三方代码与许可证会逐项记录在 `THIRD_PARTY_NOTICES.md`。

- [Rigs of Rods](https://github.com/RigsOfRods/rigs-of-rods)（GPL-3.0）：节点/梁、三角化、机盖/车门/保险杠可开可掉的 flexbody 做法，以及 `submesh` / `contacters` / `detacher` 的功能参考。未复制代码。
- [BeamNG Blender JBeam Editor](https://github.com/BeamNG/Blender-JBeam-Editor)（MIT）：JBeam 格式、整车子 `.pc` 导入和节点/梁/三角编辑的解析参考。
- [Jolt Physics](https://github.com/jrouwe/JoltPhysics) / [Jolt JNI](https://github.com/stephengold/jolt-jni)（MIT）：碰撞、约束和软体后端参考。
- [BlockPhysics](https://github.com/emortaldev/BlockPhysics)（MIT）：Minecraft 侧 Jolt 初始化、对象层、射线和接触监听参考。
- [FoxPhysic](https://github.com/Atimenka/FoxPhysic)（MIT）：XPBD 软体、自碰撞、撕裂、命令和公共 API 参考。
- [beamng-lan-multiplayer](https://github.com/L1ttleWizard/beamng-lan-multiplayer)（未提供许可证）：损伤增量同步、ghost mode 和 reset 的功能参考。未复制代码。
- [BeamNGpy](https://github.com/BeamNG/BeamNGpy)（MIT）：自动碰撞测试与传感器工具参考。

