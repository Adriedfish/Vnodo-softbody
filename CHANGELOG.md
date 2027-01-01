# Vnodo 0.72beta

**T15 软体碰撞公开测试版**  
`Minecraft 1.20.1` · `Forge` · `Java 17`

> 公开版还停在 2026-11-22 的 `0.7.1-beta`。这一次直接跳到 **0.72beta**。中间隔着整轮物理重写、DeepSeek 阶段的 0.7.2 / 0.7.3 / Bc 内核 / bcfix，以及后面连续多轮碰撞、掉件、驾驶和地形返工。这不是小修小补，是把 T15 从“能开、能撞、但到处漏”重新做到能拿出来给人试。

Vnodo 0.72beta 是给 Vettura T15 皮卡用的软体碰撞公开测试版。这个文件面向 Minecraft 1.20.1 和 Forge，需要 **Vettura Forge 1.2.9** 和 **Vextris**。其他 Vettura 版本加载不了这个测试版。

按交接文档、更新日志、修复报告和后来的回归记录，这一版累计处理 **62 项**有出处的问题。多数先在无头测试里复现和回归。*0.72beta 还没有完成完整的游戏内验收，所以这是公开测试版。*

---

## 这一版做了什么

车身不再只是一块硬盒子。0.72beta 把 T15 当成节点和连接梁来算，撞完留下的形状，才是你开走时那副车。皮卡不再是撞一下只换一张凹图的硬壳。撞得够狠时，这些连接可以缩短、折叠、撕开或者断开，你开走时留下的，就是撞完之后那副形状。

### 软体车身

- T15 车身按节点和连接梁计算。撞击会改变梁的长度，部分连接可以缩短、折叠、撕开或断开。
- 撞完可以留下凹坑、折痕和断开的连接，而不只是换一张破损贴图。
- 前部压溃、车顶局部弯折和货厢变形都按区域处理。车头吸能，驾驶舱更硬，货厢和车顶按自己的结构让出去。
- 发动机舱纵向梁按位置逐步压溃。轻碰和狠撞不该留下同一种折痕。
- 永久褶皱跟塑性应变走，相邻折痕会互相过渡，减少整车一起塌成一团的感觉。
- A 柱可以按斜向受力让出去，车顶按局部载荷弯折，左右两侧分开计量。

### 撞击角度和留下的损伤

- 碰撞不是一段写死的动画。同一辆车、同一堵墙、差不多的速度，先正面撞一次，再让左前角先碰上，两次残骸不该长得一模一样。
- 正撞更常见的是车头往后收、前部结构折起来。偏着撞，先碰到的那一侧通常更惨。
- 偏撞会按横梁实际接触范围计算力臂，并计入车架和外板的切向摩擦。内部压溃冲量会扣掉重复计算的偏航分量。
- 车停下来以后先别急着修，等几秒再看。有一部分动作会回一点，真正留下来的是凹坑、折痕和已经断开的连接。短暂回弹不等于永久压溃。
- 高速正撞后，车顶和货厢也会留下局部弯折，不再整片保持原样。
- 连续再撞一次时，旧损伤会留在车上，新损伤叠在已经变形的结构上。
- 低速靠近墙面时会更早细分碰撞计算，减轻轻碰留下的夸张折痕。

### 零件脱落

- 零件也不是一撞就集体消失。机盖、车门、保险杠这类东西，如果周围还有连接撑着，就可能继续挂在车上，而不是直接没了。
- 车门缝各自独立。尾门内部有加强。零件是否脱落，看驾驶舱地板等残余连接还在不在。只剩一根连接时，零件可以继续挂着；连接全部断开后，才会完全分离。
- 结构完全断开后，Vnodo 会把这块零件当成单独物体，计算它的位置、旋转、掉落和停住。
- 掉下来的零件会在世界里显示，并保留原来的大致外形，不再只剩一块看不见的碰撞。
- 已经被 Vnodo 接管的车，改由 Vnodo 处理掉件，避免 Vettura 原掉件和软体掉件同时决定同一场碰撞。

### 碰撞、地形和两车相撞

- 碰撞箱跟着变形后的外壳走。车头已经瘪了，就不该还顶着新车时那块隐形砖。
- 碰撞箱细分可选 `500`、`250`、`125` 毫米。不确定就先用 **250 毫米**。车身倾斜或转向后，碰撞范围也会跟着转。
- 高速和薄墙碰撞会做扫掠检测，减少直接穿过去。压溃之后还会再查一次接触。
- 上下坡按路面接触处理，减少把坡道误判成撞墙。土径、耕地和方块接缝也不该轻易把车弹飞。轮胎支撑改从碰撞盒顶面取样，浅坡按路面解开，接缝之后还会再查一次墙。
- 两车相撞时，按实际接触点和双方质量分配冲击，减少互相重叠，或只有一侧受伤。整段 tick 都会扫掠，不相交的车壳会先被排除。

### 驾驶和手感

- 物理可以继续用默认档，也可以改成软或硬，或者打开分区滑条自己调。想先看金属动起来，从软档开始比较容易。硬档会保住更多原来的形状。
- 分区可以分别调前保险杠、机盖、车身、车斗、后车身、尾门和车轮。软模式下的连接屈服和压缩也跟这些分区调节走。
- 车轮行程、转速、转向和接地按轴、按侧同步，前轮画面会跟着转向走。
- 调试信息测试时有用，只想开车的话可以在 Vnodo 设置里关掉。
- 可选查看一段时间的撞墙记录和永久应变热图，方便对照撞完留下的形状。

这一版还带着从 0.7.1-beta 一路修过来的出生、驾驶、地形和性能问题。具体每一项原来是什么情况、后来怎么处理，见下面的 62 项清单。0.72beta 仍是公开测试版，完整游戏内验收还没做完。

---

## 这一版的分量

| 项目 | 内容 |
| --- | --- |
| 上一公开版 | `0.7.1-beta`，2026-11-22 |
| 这一版 | `0.72beta` |
| 有记录的处理项 | **62** |
| 覆盖范围 | 出生、驾驶、碰撞、地形、掉件、性能 |
| 当前状态 | 公开测试版，建议先单人试 |

---

## 修复了多少，修了哪些

从 0.7.1-beta 到这一版，累计处理 **62** 项问题。断更这段时间里，出生、驾驶、碰撞、地形、掉件和性能是一起返工的。有记录的条目会写原来的情况和这次的处理。多数先在无头测试里复现和回归。

### 出生、姿态和刚上车

1. 出生后掉轮。轮胎节点改名后，出生第一帧目标位置会突然抬起，四根系留断开，四个轮组一起掉。现在轮胎按轮组识别，出生回放里不再整组脱落。
2. 出生朝向错误，车头和物理朝向对不上。桁架先按世界方向取前后节点，再旋转，姿态会整体错位。现在先建车再按出生朝向放置。
3. 非零朝向时车辆开不走。轮毂轴被写死成世界方向，车歪着出生时驱动力变成侧向和竖向。现在按左右轮毂求轴。
4. 慢转弯时车壳被拧歪。塑性偏移只在转角够大时才旋转，慢转会丢掉朝向。现在每 tick 都按当前姿态旋转塑性。
5. 坡道上只按水平朝向还原，车壳姿态失真。渲染和放置原来只看水平朝向。现在按完整姿态放置和还原。
6. 出生时车轮陷进地面。车架高度按质心放置后，轮底会低于地面约 2 厘米。现在按最低节点对齐地面。
7. 地面高度为负时，台阶抬升失效，车开不走。台阶检测把“找到地面”写成了必须大于 0，负高度地形全部失效。现在找不到地面时用单独标记。
8. 前轮画面不跟着转向。软体模式取消了原转向写入，前轮目标和画面都停在 0。现在把转向同步回去。
9. 刚启动时发动机舱突然损坏。
10. 刚启动时节点卡住一下。
11. 生成后轮胎持续抖动。
12. 发动机无法启动。软体模式提前返回，发动机状态机没有被推进。现在驱动速度和发动机 tick 都接回传动。
13. 出生落地阶段格架自己折叠，新车还没撞就已经损坏。折叠和塑性默认开着，落地就会自己折。现在只在碰撞窗口里打开。
14. 刚生成那一帧把附着位移当成急减速，一次断开五百多根梁。现在首帧只做种子，不再把附着位移当成撞击惯性。
15. 车轮节点把车身姿态带偏。轮组节点参与姿态计算后，车身会被带歪。现在姿态按车架节点计算。
16. 侧倾方向算反。侧倾符号反了，车身倾斜方向和画面不一致。现在按车架左右和上方重算。

### 驾驶、动力和停车

17. 持续给油后速度掉下去，甚至倒退。后轴约束不足时，驱动到一定速度后轮轴翻转，车会减速甚至倒退。现在补上跨车架支撑，并按实际轮速回传。
18. 车轮缺少正常滚动，驱动力传不出去。轮圈被辐条限制后，切向驱动传不到地面。现在轮速和切向力按实际轮轴计算。
19. 全油门加速时驱动力来回抽。接地和离合采样不稳，驱动力会在高低之间跳。现在按整车速度和相邻轮速处理。
20. 升到高挡后不再继续加速。高速阻尼过大，高挡后速度上不去。现在阻尼按车速和轮组分开处理，升挡期间也加了保护。
21. 低速行驶时锚点按绝对速度阻尼，大约 20 km/h 就开始打滑。现在锚点阻尼改成相对车架速度。
22. 地面摩擦每个子步都把速度乘掉一截，车开着开着自己停住。现在改成库仑摩擦加滑移，低速才加强抓地。
23. 正常行驶也会触发锚点屈服，车被额外卡住。现在锚点屈服只在碰撞窗口里生效。
24. 行驶加速度上限过低，车壳跟不上车架。现在行驶和碰撞使用分开的加速度上限。
25. 自动倒挡时仍然同时刹车。现在倒挡按传动状态处理，不再一边倒车一边刹车。
26. 多辆车共用上一次驾驶输入。现在每辆车使用自己的输入。
27. 车轮行程、转速、转向和接触没有按轴同步。现在按轴、按侧同步这些量。
28. 停车后车辆仍在缓慢挪动。现在停车状态会检查残余运动。
29. 直行也会留下可见损伤。能量账和可见变形原来混在一起。现在直行可见损伤按单独标准计量。

### 碰撞、压溃和车身损坏

30. 一次碰撞瞬间断开大量梁，整车同步坏掉。局部断梁会按整组规则连锁扩散。现在断梁按局部连接处理，不再一根断就整组掉。
31. 机盖和两侧车门在极短时间内一起脱落。同步掉件和内部断梁都能触发整组移除。现在按残余连接判断，车门缝分开处理。
32. 碰撞像橡皮，车头被整体往下按。原来外壳挡住之后，阻挡动量没有充分回给整车。现在把外壳阻挡动量反馈给车辆，并按整段位移做扫掠。
33. 撞击时几乎没有渐进压溃，而是硬停。刚体先停住后，软壳只看到残余速度，撞痕按爬行速度计算。现在按撞击前的到达速度结算。
34. 高速或薄墙碰撞时穿过去。一个 tick 的位移会跨过薄墙。现在对高速和薄墙做扫掠，并在压溃后再查接触。
35. 同一速度只改起步位置，损坏结果差很多。接触时刻不同，断梁和后移会差一截。现在用多起点回放约束这种差异。
36. 偏置碰撞后转角过大。偏航冲量被重复计算。现在按接触范围算力臂，并扣掉重复的偏航分量。
37. 两车相撞时互相重叠，或只有一侧受伤。原来缺少按接触点的双向冲量。现在按实际接触点和双方质量分配。
38. 高速碰撞后回弹过大，永久变形留不住。卸载后压溃会弹回去。现在卸载后保留更多永久压溃。
39. 车顶和货厢在高速正撞后仍然过于整齐。原来这两处缺少局部弯折。现在按区域做车顶和货厢屈曲。
40. 车顶静压按每个节点重复施加，载荷被放大。26 kN 总载荷被按节点各加一次。现在改成均摊。
41. 节点陷入方块过半后，会从墙的背面被推出去。现在记录撞击来向，不允许沿运动方向从背面出去。
42. 乘员舱不够硬，整舱跟着车头一起被压扁。现在乘员舱按更硬的笼子处理，车头吸能，舱体主要传导。
43. 实机撞墙几乎没有形变，因为刚体先停、软壳够不到墙。现在壳体没有墙接触、但整车速度骤降时，仍按同一次撞击处理。
44. 低速轻碰也会折出夸张折痕。现在低速接近墙面时更早细分碰撞计算。
45. 翻滚时上驾驶舱撞地的反力没有传回底盘。现在把这段地面反力传回车架。
46. 过坎或落地时向上弹射过大。现在限制上升方向的弹射力。
47. 超频梁被削弱后，塑性预算没有一起缩小，能多吃很多倍塑性功。现在频率缩放时同步缩小塑性预算。

### 地形、路缘和碰撞箱

48. 上下坡被误判成撞墙。坡面被当成竖直墙后，车会卡住或弹开。现在按道路形状和路面法线处理。
49. 经过土径、耕地或方块接缝时突然弹飞。接缝被当成障碍。现在区分可支撑的路沿和真正的墙撞。
50. 碰撞箱位置、尺寸和车身对不上。现在按当前车身节点重算各段范围，并去掉已经脱落的节点。
51. 停车后碰撞箱逐渐漂移，上车后又突然跳回。现在碰撞箱跟随当前外壳，空分段不再沿用上一帧范围。
52. 大约 0.2 米高的路缘被碰撞过滤直接忽略。现在降低忽略门槛，低路缘重新进入碰撞。
53. 新格架车身缺少碰撞三角面，墙只能被稀疏节点碰到。现在按面板补上车身三角面。
54. 渲染骨骼没有跟上模型轴心。现在缓存骨骼跟随渲染轴心。

### 掉件、铰链和结构

55. 掉落零件不显示。原模组绘制掉件时取不到对应渲染器。现在掉件在世界坐标里绘制。
56. Vettura 原掉件和 Vnodo 软体掉件互相打架。现在已被接管的车改由 Vnodo 按残余连接处理掉件。
57. 轮胎系留挂到未锚定节点，被拉长后崩断。现在系留挂到最近的锚定结构。
58. 车门铰链被拉断后连带掉门。现在提高门铰链强度，并让车门缝各自独立。
59. 铰链和焊缝额定偏低，零件过早断开。现在上调铰链和焊缝额定。
60. 节点脱挂后飞出，没有滑脱系绳。现在加上滑脱系绳，真正脱挂的节点会被拉回。

### 性能和误报

61. 软体求解太重，单 tick 要二十多毫秒。现在改用更稳的积分，并减少空地形查询和重复快照。
62. 锚点滞后误报，被墙压住的节点也被算成三十米滞后。现在只报告弹性滞后，不再把被墙压住的节点算进去。

> 另外还做了这些配套修正：锁定 Vettura 1.2.9，补上碰撞箱细分，减少空地形查询，并给双车碰撞加上扫掠检测。软模式会保留更多卸载后的压溃，车顶和货厢的弯折也收得更局部。

---

## 还没修完

先看完这段，再决定要不要只凭一次碰撞给这模组下结论。0.72beta 是公开测试版，碰撞观感还在调。

- 修车后可能出现车身已经修好、碰撞范围还是旧的情况。修车请当成要测的功能，不要默认它已经完全可靠。
- 一次游戏里的第一次撞击，掉件时机仍需实机确认。
- 多人游戏里的损伤同步，还没有在真实联机里验证过。
- 高速狠撞时仍可能出现卡顿尖峰。
- 金属褶皱和真车比，还有差距。
- 满舵持续转弯时，后轮空转和侧滑还要继续校准。
- 调试 HUD 可能默认开着，可以在 Vnodo 设置里关掉。

这些都不等于车不能开、不能撞，只说明这一版是给愿意试软体、并且愿意反馈哪里还不对劲的人用的。

---

## 安装

这个测试版面向 Minecraft Java 版 1.20.1 和 Forge，需要 Vettura Forge 1.2.9 和 Vextris。其他 Vettura 版本加载不了，进游戏前先看文件名。

需要的环境：

```text
Minecraft Java 1.20.1
Forge 47.x
Java 17
Vettura Forge 1.2.9
Vextris
```

把 Vettura、Vextris 和 `vnodo-0.72beta.jar` 放进同一个 `mods` 文件夹，旧版 Vnodo 先移出去。一个实例里不要同时留两个 Vnodo。先备份世界。第一次请用单人测试档，不要直接开进你很在乎的长期生存档。

```text
mods/
  Vettura Forge 1.2.9
  Vextris
  vnodo-0.72beta.jar
```

1. 使用 Minecraft Java 1.20.1、Forge 和 Java 17。
2. 先安装 Vettura Forge 1.2.9 和 Vextris。
3. 把 `vnodo-0.72beta.jar` 放进同一个 `mods` 文件夹。
4. 旧版 Vnodo 先移出去。一个实例里不要同时留两个 Vnodo。
5. 第一次运行前先备份世界。更稳妥的做法是先开一个单人测试档。

核对文件时，用这个校验值：

```text
vnodo-0.72beta.jar
SHA-256 f7b0accbb7950a5b3cf152fbc4ad83182ea1f68295b16a9812a3b7154ce47a6e
```

---

## 第一次试车

第一次试车可以很简单。生成一辆 T15，找一段直路，去撞一面平墙。撞完等几秒，绕车走一圈，看保险杠、机盖、翼子板和车门缝。然后再生成一辆新车，换个速度，或者改成角先撞。如果想确认损伤有没有留下来，可以把残骸停在原地，或者过一会儿重进世界，看瘪掉的形状还在不在。

```text
1. 生成一辆 T15
2. 留出加速距离
3. 撞一面平墙
4. 等几秒
5. 绕车看保险杠、机盖、翼子板和车门缝
6. 再生成一辆新车，换速度，或改成角先撞
7. 把残骸停在原地，或重进世界，看变形还在不在
```

---

## 反馈

如果要反馈问题，比较有用的信息是：Vettura 版本、Vextris 版本、单人还是多人、用的哪一档预设、大概多快、撞到了什么、你本来以为会看到什么。一张截图或一小段录像，比一句“物理坏了”有用得多。贴日志之前，先把私人信息去掉。

```text
Vettura 版本：
Vextris 版本：
单人 / 多人：
预设：
大概车速：
撞到了什么：
你本来以为会看到什么：
```

源码和发布页：[https://github.com/Adriedfish/Vnodo-softbody](https://github.com/Adriedfish/Vnodo-softbody)  
问题反馈：[https://github.com/Adriedfish/Vnodo-softbody/issues](https://github.com/Adriedfish/Vnodo-softbody/issues)

Vnodo 是独立附属模组，不打包 Vettura 和 Vextris，也不替代这两个模组。Vettura 和 Vextris 由 Lumisern 制作，需要另外下载。Vnodo 只是在上面加软体碰撞这一层。如果你把 Vnodo 放进整合包，或者转载下载，请把署名和许可文件一起留着。按当前许可，不允许商用，也不允许放进付费整合包。

---

# Vnodo 0.72beta

**Public soft-body crash test for the T15 pickup**  
`Minecraft 1.20.1` · `Forge` · `Java 17`

> The last public build was 0.7.1-beta on 2026-11-22. This upload jumps to **0.72beta**. In between sits a full physics rewrite, the DeepSeek-stage 0.7.2 / 0.7.3 / Bc kernel / bcfix work, and later rounds on crash, detachment, driving and terrain. This is a public test build of that whole stretch, not a tiny patch.

Vnodo 0.72beta is a public test build of the soft-body crash addon for Vettura's T15 pickup. This file is for Minecraft 1.20.1 and Forge. It needs **Vettura Forge 1.2.9** and **Vextris**. Other Vettura versions will not load with this beta.

Handover notes, changelogs, repair reports and later regression records support **62 handled issues**. Most of them were reproduced and rechecked in headless tests. *0.72beta itself has not finished a full in-game acceptance pass.*

---

## What this build does

The truck is no longer just a rigid box. 0.72beta treats the T15 as nodes and beams, and the shape left after the crash is the shape you drive away with. The pickup no longer only swaps a dented texture after a hit. When the impact is hard enough, those connections can shorten, fold, tear or break.

### Soft-body shell

- The T15 body is simulated with nodes and beams. An impact can shorten, fold, tear or break those connections.
- A crash can leave dents, creases and broken connections, instead of only swapping a damage texture.
- Front crush, local roof buckling and bed deformation are handled by region. The nose absorbs energy, the cabin stays stronger, and the bed and roof yield on their own structure.
- Engine-bay rails crush progressively by position. A light tap and a hard hit should not leave the same crease.
- Permanent folds follow plastic strain, and neighbouring creases blend, so the whole body is less likely to collapse as one lump.
- A-pillars can yield on an inclined load, and the roof folds locally. Both sides of the cab are measured separately.

### Impact angle and leftover damage

- The crash is not a canned animation. Hit the same wall with the same truck at the same speed, then do it again with only the left front corner touching, and the two wrecks should not look like copies of each other.
- A straight hit tends to push the nose back and fold the front structure. An offset hit usually does more damage on the side that arrived first.
- Offset hits use the actual crossmember contact span for the lever arm, plus tangential friction on the frame and outer panels. Repeated yaw from the internal crush impulse is removed.
- After the truck stops, wait a few seconds and look again. Some of the motion is temporary. The dents, folds and broken connections that stay behind are the actual damage.
- After a high-speed frontal hit, the roof and bed can keep local buckling instead of staying perfectly tidy.
- A second crash keeps the old damage and adds new damage on top of the already deformed structure.
- Low-speed approaches subdivide the contact earlier, so a light tap is less likely to leave an exaggerated crease.

### Detached parts

- Parts do not all vanish the instant a crash starts. If a hood, door, bumper or other piece is still held by remaining connections, it can hang off the body instead of popping out of existence.
- Door seams stay independent. The tailgate is braced internally. Whether a part lets go depends on leftover connections such as the cab floor. A part held by one remaining mount can stay attached. Full separation happens only after the last connection is gone.
- If the structure fully lets go, Vnodo treats that piece as its own object and simulates its position, rotation, fall and rest.
- Detached parts are drawn in the world and keep their general shape, instead of leaving only an invisible collider.
- Trucks Vnodo is already managing use Vnodo's detachment path, so Vettura's original shedding and the soft-body path are not both deciding the same crash.

### Collision, terrain and two-truck hits

- Collision boxes follow the deformed shell. A crushed nose should not keep the same invisible brick it had when the truck was new.
- Collision-box subdivision can be `500`, `250` or `125` mm. Start with **250 mm** if you are not sure. The boxes also follow the shell when the truck is tilted or yawed.
- High-speed and thin-wall hits are swept, so the truck is less likely to tunnel straight through. Contacts are checked again after crush projection.
- Slopes are treated as road contact, which cuts down on hills being read as walls. Dirt paths, farmland and block seams should be less likely to launch the truck. Tread support is sampled from the collision-box top, shallow ramps are resolved against the road, and walls are rechecked after a seam.
- Two-truck hits use the actual contact point and both masses, which reduces overlapping and one-sided damage. The contact is swept across the tick, and shells that cannot meet are rejected before the expensive check.

### Driving and tuning

- You can stay on the default preset, switch to soft or hard, or open the region sliders and tune the body yourself. Soft is the easier place to start if you want to see the metal move. Hard keeps more of the original shape.
- Front bumper, hood, body, bed, rear body, tailgate and wheels can be tuned separately. Soft-mode mount yielding and compression also follow those region settings.
- Wheel travel, spin, steering and contact stay in sync by axle and side, and the front wheels turn with steering input.
- The debug overlay is useful while testing and can be turned off in Vnodo settings if you just want to drive.
- An optional barrier history and permanent strain heat map can be used to compare the shape left after a hit.

This build also carries the spawn, driving, terrain and performance fixes made since 0.7.1-beta. Each item below says what the problem was and what this build changed. 0.72beta is still a public test build, and a full in-game acceptance pass is not finished.

---

## Scale of this update

| Item | Detail |
| --- | --- |
| Last public build | `0.7.1-beta`, 2026-11-22 |
| This build | `0.72beta` |
| Documented handled issues | **62** |
| Coverage | Spawn, driving, crash, terrain, detachment, performance |
| Status | Public test build, single-player first |

---

## How many bugs were fixed, and which ones

From 0.7.1-beta to this build, **62** issues were handled. Spawn, driving, crash, terrain, detachment and performance were reworked together during the long gap. Where the records support it, each line below notes the old behaviour and the change. Most of them were reproduced and rechecked in headless tests.

### Spawn, pose and first drive

1. Wheels fell off immediately after spawn. After the tyre nodes were renamed, the first tick yanked the targets and broke the four tethers, so all four wheel groups detached. Tyres are now recognised by wheel group, and the spawn replay no longer drops the groups.
2. Spawn heading was wrong, and the visual truck disagreed with the physics heading. The truss picked front and rear nodes in world axes before rotation, so the pose frame was skewed. The vehicle is now built first and then placed on the spawn orientation.
3. The truck refused to drive at a non-zero yaw. The hub axle was hard-coded to a world axis, so drive force became sideways or vertical when the truck spawned turned. The axle is now taken from the left and right hubs.
4. The shell twisted during a slow turn. Plastic offsets rotated only after a large heading change, so a slow turn lost the rotation. Plastic is now rotated every tick.
5. Slope pose was rebuilt from yaw only, which warped the body. Placement and rendering used heading alone. Both now use the full orientation.
6. Wheels spawned slightly inside the ground. Placing the chassis by centre of mass left the tyre bottoms about 2 cm below the surface. The lowest node is now aligned to the ground.
7. Step-up failed on terrain below y=0, which left the truck unable to drive. Ground detection treated a hit as valid only above 0, so negative terrain never stepped up. A missing hit now uses a separate marker.
8. Front wheels did not turn visually with steering input. Soft-body mode cancelled the original steer write, so the wheel targets and the picture stayed at 0. Steering is now copied back.
9. The engine bay broke as soon as the truck was started.
10. Nodes hitched on the first drive tick.
11. Tyres jittered after spawn.
12. The engine failed to start. Soft-body mode returned early and never advanced the engine state. Drive speed and the engine tick are now wired back into the drivetrain.
13. The lattice folded during spawn settle, so a new truck was already damaged. Folding and plasticity were on by default and fired during landing. They now open only inside the crash window.
14. The first spawn tick treated attach shift as a hard deceleration and broke more than five hundred beams. The first tick now only seeds the state.
15. Wheel nodes pulled the body pose off. Wheel nodes were included in the pose solve and skewed the body. Pose is now taken from the chassis nodes.
16. Roll was computed with the wrong sign. The body leaned the wrong way. Roll is now rebuilt from the chassis right and up axes.

### Driving, power and parking

17. Speed fell away under constant throttle, sometimes into reverse. Weak rear-axle support let the axle flip after the truck reached speed. Cross-frame bracing was added, and wheel speed is fed back from the actual hubs.
18. Wheels lacked normal rotation, so drive force could not carry the truck. Tangential drive was not reaching the ground. Wheel speed and tangential force now follow the real axle.
19. Drive force oscillated under full throttle. Unstable contact and clutch sampling made the force jump. Drive now uses vehicle speed and neighbouring wheel-speed samples.
20. The truck no longer accelerated after an upshift into a high gear. High-speed damping was too strong. Damping is now split by vehicle speed and wheel group, and upshifts are held through the shift.
21. Anchor damping used absolute speed, which made the truck slip at about 20 km/h. Anchor damping now uses velocity relative to the chassis.
22. Ground friction multiplied speed down every substep until the truck stopped itself. Friction is now Coulomb plus slip, with the strong grab limited to low speed.
23. Anchor yielding during ordinary driving held the truck back. Anchor yield now applies only inside the crash window.
24. The drive acceleration cap was too low, so the shell lagged the chassis. Drive and crash now use separate acceleration caps.
25. Automatic reverse still applied the brakes. Reverse now follows the drivetrain state.
26. Multiple trucks shared the last driving input. Each truck now keeps its own input.
27. Wheel travel, spin, steering and contact were not kept in sync by axle. Those values are now synchronised by axle and side.
28. The truck still crept after it should have parked. Parked motion is now checked.
29. Straight-line driving left visible damage. Energy accounting and visible deformation were mixed together. Straight-line visible damage is now measured on its own.

### Crash, crush and body damage

30. Hundreds of beams broke in one instant, and the whole body failed together. A local break could cascade through a whole group. Breaks now stay with the local connections.
31. Hood and both doors detached within a few milliseconds. Synced part loss and internal breaks could both remove a whole group. Release now follows remaining connections, and door seams stay separate.
32. Crash damage looked like rubber, with the nose pushed straight down. After the shell was blocked, the blocking momentum was not fully returned to the truck. The shell now feeds that momentum back to the vehicle, and the contact is swept across the full travel.
33. Impacts stopped hard, with almost no progressive crush. The rigid hull stopped first, so the shell only saw the leftover crawl speed. Crush is now sized from the arrival speed before the hit.
34. High-speed or thin-wall hits tunnelled through the obstacle. One tick of travel could cross a thin wall. High-speed and thin-wall hits are now swept, and contacts are rechecked after crush.
35. The same speed produced very different damage just because the start position changed. Contact timing changed the break count and the rearward travel. Multi-start replays now constrain that spread.
36. Offset impacts yawed the truck too far. Yaw impulse was counted twice. The lever arm now follows the contact span, and the repeated yaw component is removed.
37. Two trucks overlapped, or only one truck took damage. The old path lacked a two-way impulse at the contact point. The hit is now shared by contact point and both masses.
38. High-speed hits bounced back too far and lost permanent crush. Crush sprang back after unloading. More of the crush is now kept after the load comes off.
39. Roof and bed stayed too tidy after a high-speed frontal hit. Those regions lacked local buckling. Roof and bed buckling are now handled by region.
40. Roof crush load was applied once per node, which multiplied the total force. A 26 kN total load was added on every node. The load is now shared out.
41. A node buried more than halfway into a block was pushed out the back face. The incoming direction is now stored, and the node cannot exit along the travel direction through the back.
42. The cabin crushed with the nose, instead of staying a stronger cage. The cabin is now treated as a stronger cage. The nose absorbs energy, and the cabin mainly carries the load.
43. In-game wall hits left almost no deformation, because the rigid hull stopped first and the soft shell never reached the wall. A sudden speed drop now still counts as the same crash when the shell itself never touched the wall.
44. Light low-speed taps left exaggerated creases. Low-speed approaches now subdivide the contact earlier.
45. Upper-cab ground reactions during a rollover were not transferred back to the chassis. Those ground reactions are now passed back to the chassis.
46. Launch force on bumps or landings was too strong. Upward launch force is now limited.
47. Frequency-capped beams kept an oversized plastic budget, so they could absorb many times too much plastic work. The plastic budget is now scaled down with the frequency cap.

### Terrain, curbs and collision boxes

48. Slopes were treated like walls. A ramp read as a vertical wall, so the truck stuck or bounced. Road shape and surface normals are now used.
49. The truck launched off dirt paths, farmland or block seams. A seam was treated as an obstacle. Supported path lips are now separated from real wall hits.
50. Collision boxes sat in the wrong place or at the wrong size. Section bounds are now rebuilt from the current body nodes, and detached nodes are skipped.
51. Collision boxes drifted while parked, then snapped back when the player entered. Boxes now follow the current shell, and empty sections no longer keep the previous frame's bounds.
52. A roughly 0.2 m curb was ignored by collision filtering. The ignore threshold was lowered, so low curbs are collided with again.
53. The new lattice body missed collision triangles, so walls only met a sparse point cloud. Body triangles are now built from the panels.
54. Cached render bones did not follow the model pivot. Cached bones now follow the renderer pivot.

### Detachment, hinges and structure

55. Detached parts did not render. The original part draw could not recover the matching renderer. Loose parts are now drawn in world space.
56. Vettura's original part shedding fought Vnodo's soft-body detachment. Managed trucks now use Vnodo's remaining-connection rule.
57. Tyre tethers attached to unanchored nodes, then stretched until they snapped. Tethers now attach to the nearest anchored structure.
58. Door hinges stretched until they broke and took the doors with them. Door hinge strength was raised, and door seams stay independent.
59. Hinge and weld ratings were too low, so parts let go too early. Hinge and weld ratings were raised.
60. Detached nodes flew off with no leash. A slip leash now pulls a truly detached node back.

### Performance and false reports

61. Soft-body solving was too heavy, at more than twenty milliseconds per tick. Integration was changed, and empty terrain queries plus repeated snapshots were reduced.
62. Anchor-lag reports counted wall-pinned nodes as tens of metres of false lag. Only elastic lag is reported now.

> Related fixes also pinned Vettura 1.2.9, added collision-box subdivision, skipped empty terrain queries, and swept two-truck contacts across the tick. Soft mode now keeps more crush after unloading, and roof and bed buckling stay more local.

---

## Still open

Please read this part before you judge the addon from one crash. 0.72beta is a public test build. The crash look is still being tuned.

- Repair may leave an old collision shape even after the body looks fixed. Treat repair as something to test, not something to trust blindly.
- Part loss on the first impact of a session still needs in-game checking.
- Multiplayer damage sync has not been verified in a real session.
- Heavy crashes can still hitch.
- Metal folds are still short of a real vehicle crash.
- Rear-wheel spin and slide during a held full-steer turn still need calibration.
- The debug HUD may be on by default. It can be turned off in Vnodo settings.

None of that means the truck cannot be driven or crashed. It means this is the version for people who want to try the soft-body work and report what still feels wrong.

---

## Install

This beta is built for Minecraft Java Edition 1.20.1 with Forge. It needs Vettura Forge 1.2.9 and Vextris. Other Vettura versions will not load with this build, so check the filenames before you launch.

Required environment:

```text
Minecraft Java 1.20.1
Forge 47.x
Java 17
Vettura Forge 1.2.9
Vextris
```

Put Vettura, Vextris and `vnodo-0.72beta.jar` in the same `mods` folder, and remove any older Vnodo JAR first. Do not keep two Vnodo versions in one instance. Back up the world. The first runs belong in a single-player test world, not in a long survival save you care about.

```text
mods/
  Vettura Forge 1.2.9
  Vextris
  vnodo-0.72beta.jar
```

1. Use Minecraft Java 1.20.1, Forge and Java 17.
2. Install Vettura Forge 1.2.9 and Vextris first.
3. Put `vnodo-0.72beta.jar` in the same `mods` folder.
4. Remove any older Vnodo JAR. Do not keep two Vnodo versions in one instance.
5. Back up the world before the first run. A single-player test world is the safer place to start.

Check the file with this hash:

```text
vnodo-0.72beta.jar
SHA-256 f7b0accbb7950a5b3cf152fbc4ad83182ea1f68295b16a9812a3b7154ce47a6e
```

---

## First test

A first test can stay simple. Spawn a T15, give yourself a straight stretch of road, and hit a flat wall. After the impact, wait a few seconds and walk around the truck. Look at the bumper, hood, fenders and the gap around the doors. Then spawn a fresh truck and try a different speed or a corner-first hit. If you want to see whether the damage stayed, leave the wreck there, or reload the world later and check that the crushed shape is still there.

```text
1. Spawn a T15
2. Leave room to accelerate
3. Hit a flat wall
4. Wait a few seconds
5. Walk around the bumper, hood, fenders and door gaps
6. Spawn a fresh truck and try another speed or a corner-first hit
7. Leave the wreck, or reload the world, and check that the crush is still there
```

---

## Feedback

If you report a problem, the useful details are the Vettura version, the Vextris version, whether you were in single-player or multiplayer, the preset, the approximate speed, what you hit, and what you expected to see. A screenshot or a short clip helps more than a one-line "physics is broken". Strip private information out of logs before you paste them.

```text
Vettura version:
Vextris version:
Single-player / multiplayer:
Preset:
Approximate speed:
What you hit:
What you expected to see:
```

Source and releases: [https://github.com/Adriedfish/Vnodo-softbody](https://github.com/Adriedfish/Vnodo-softbody)  
Bug reports: [https://github.com/Adriedfish/Vnodo-softbody/issues](https://github.com/Adriedfish/Vnodo-softbody/issues)

Vnodo is an independent addon. It does not bundle Vettura or Vextris, and it does not replace those mods. Vettura and Vextris are made by Lumisern and have to be downloaded separately. Vnodo only adds the soft-body crash layer on top. If you put Vnodo in a modpack or mirror the download, keep the credit and the license files with it. Commercial use and paid packs are not allowed under the current license.
