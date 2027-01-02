Vnodo adds soft-body crash physics to Vettura's T15 pickup. If you already drive that truck around and the vanilla-style damage never felt like a real crash, this addon is the extra layer that makes the body actually give way. The pickup is no longer a rigid box that only swaps a dented texture after a hit. Vnodo treats the body as a network of nodes and beams. When you hit something hard enough, those connections can shorten, fold, tear, or break, and the shape that remains is the shape you drive away with.

The useful part is that the crash is not a canned animation. Hit the same wall with the same truck at the same speed, then do it again with only the left front corner touching, and the two wrecks should not look like copies of each other. A straight hit tends to push the nose back and fold the front structure. An offset hit puts more of the mess on the side that arrived first. After the truck stops, wait a moment and look again. Some of the motion is temporary. The dents, folds, and broken connections that stay behind are the actual damage.

Parts do not all vanish the instant a crash starts. If a hood, door, bumper, or other piece is still held by remaining connections, it can hang off the body instead of popping out of existence. Once the structure around it has fully let go, Vnodo treats that piece as its own object and simulates it separately. That is also why this beta takes over Vettura's original part-shedding path for trucks that Vnodo is already managing: the addon wants the leftover structure to decide what falls off, not two systems fighting over the same crash.

You can leave the physics on the default preset, switch to soft or hard, or open the region sliders and tune the body yourself. Soft is the easier place to start if you want to see the metal move. Hard keeps more of the original shape. Collision boxes follow the deformed shell, so a crushed nose should not keep the same invisible brick it had when the truck was new. If the boxes feel too coarse or too expensive, Vnodo can subdivide them at 500 mm, 250 mm, or 125 mm. Most people should start at 250 mm. The debug overlay is useful while testing and can be turned off in Vnodo settings if you just want to drive.

This beta is built for Minecraft Java Edition 1.20.1 with Forge. It needs Vettura Forge 1.2.9 and Vextris. Other Vettura versions will not load with this build, so check the filenames before you launch. Put Vettura, Vextris, and vnodo-0.72beta.jar in the same mods folder, and remove any older Vnodo JAR first. Do not keep two Vnodo versions in one instance. Back up the world. The first runs belong in a single-player test world, not in a long survival save you care about.

A first test can stay simple. Spawn a T15, give yourself a straight stretch of road, and hit a flat wall. After the impact, wait a few seconds and walk around the truck. Look at the bumper, hood, fenders, and the gap around the doors. Then spawn a fresh truck and try a different speed or a corner-first hit. If you want to see whether the damage stayed, leave the wreck there, or reload the world later and check that the crushed shape is still there. Repair is supposed to restore the body, but this beta can still leave the collision shape behind after the model looks fixed, so treat repair as something to test rather than something to trust blindly.

Please read this part before you judge the addon from one crash. 0.72beta is a public test build. The crash look is still being tuned. A heavy hit can hitch. The first impact of a session may still have timing issues around part loss. Multiplayer damage sync has not been proven in a real session. The debug HUD may be on by default. None of that means the truck cannot be driven or crashed; it means this is the version for people who want to try the soft-body work and report what still feels wrong.

If you report a problem, the useful details are the Vettura version, the Vextris version, whether you were in single-player or multiplayer, the preset, the approximate speed, what you hit, and what you expected to see. A screenshot or a short clip helps more than a one-line "physics is broken". Strip private information out of logs before you paste them.

Vnodo is an independent addon. It does not bundle Vettura or Vextris, and it does not replace those mods. Vettura and Vextris are made by Lumisern and have to be downloaded separately. Vnodo only adds the soft-body crash layer on top. If you put Vnodo in a modpack or mirror the download, keep the credit and the license files with it. Commercial use and paid packs are not allowed under the current license.

Source and releases: https://github.com/Adriedfish/Vnodo-softbody
Bug reports: https://github.com/Adriedfish/Vnodo-softbody/issues
License: CC BY-NC-SA 4.0

---

Vnodo 给 Vettura 的 T15 皮卡加上软体碰撞。如果你已经在开这辆车，但总觉得原版那种撞完换贴图不够像真撞，这个附属就是补上那一层：让车身真的让出去。皮卡不再是一块硬盒子，撞一下只换一张凹图。Vnodo 把车身当成节点和连接梁来算。撞得够狠时，这些连接可以缩短、折叠、撕开或者断开，你开走时留下的，就是撞完之后那副形状。

比较有用的一点是，碰撞不是一段写死的动画。同一辆车、同一堵墙、差不多的速度，先正面撞一次，再让左前角先碰上，两次残骸不该长得一模一样。正撞更常见的是车头往后收、前部结构折起来。偏着撞，先碰到的那一侧通常更惨。车停下来以后先别急着修，等几秒再看。有一部分动作会回一点，真正留下来的是凹坑、折痕和已经断开的连接。

零件也不是一撞就集体消失。机盖、车门、保险杠这类东西，如果周围还有连接撑着，就可能继续挂在车上，而不是直接没了。周围结构彻底断开之后，Vnodo 会把这块零件当成单独的物体来算。这也是这个测试版要接管 Vettura 原掉件路径的原因：已经被 Vnodo 管着的车，应该由剩下的结构决定掉什么，而不是两套逻辑同时抢同一场碰撞。

物理可以继续用默认档，也可以改成软或硬，或者打开分区滑条自己调。想先看金属动起来，从软档开始比较容易。硬档会保住更多原来的形状。碰撞箱会跟着变形后的外壳走，所以车头已经瘪了，就不该还顶着新车时那块隐形砖。如果觉得碰撞箱太粗或者太吃性能，可以改成 500、250 或 125 毫米细分。大多数人先用 250 毫米就行。调试信息测试时有用，只想开车的话可以在 Vnodo 设置里关掉。

这个测试版面向 Minecraft Java 版 1.20.1 和 Forge，需要 Vettura Forge 1.2.9 和 Vextris。其他 Vettura 版本加载不了，进游戏前先看文件名。把 Vettura、Vextris 和 vnodo-0.72beta.jar 放进同一个 mods 文件夹，旧版 Vnodo 先移出去。一个实例里不要同时留两个 Vnodo。先备份世界。第一次请用单人测试档，不要直接开进你很在乎的长期生存档。

第一次试车可以很简单。生成一辆 T15，找一段直路，去撞一面平墙。撞完等几秒，绕车走一圈，看保险杠、机盖、翼子板和车门缝。然后再生成一辆新车，换个速度，或者改成角先撞。如果想确认损伤有没有留下来，可以把残骸停在原地，或者过一会儿重进世界，看瘪掉的形状还在不在。修车按理说应该把车身恢复，但这个测试版仍可能出现模型已经修好、碰撞范围还是旧的情况，所以修车请当成要测的功能，不要默认它已经完全可靠。

先看完这段，再决定要不要只凭一次碰撞给这模组下结论。0.72beta 是公开测试版，碰撞观感还在调。狠撞时可能会卡一下。一次游戏里的第一次撞击，掉件时机仍可能有问题。多人游戏里的损伤同步，还没有在真实联机里验证过。调试 HUD 可能默认开着。这些都不等于车不能开、不能撞，只说明这一版是给愿意试软体、并且愿意反馈哪里还不对劲的人用的。

如果要反馈问题，比较有用的信息是：Vettura 版本、Vextris 版本、单人还是多人、用的哪一档预设、大概多快、撞到了什么、你本来以为会看到什么。一张截图或一小段录像，比一句“物理坏了”有用得多。贴日志之前，先把私人信息去掉。

Vnodo 是独立附属模组，不打包 Vettura 和 Vextris，也不替代这两个模组。Vettura 和 Vextris 由 Lumisern 制作，需要另外下载。Vnodo 只是在上面加软体碰撞这一层。如果你把 Vnodo 放进整合包，或者转载下载，请把署名和许可文件一起留着。按当前许可，不允许商用，也不允许放进付费整合包。

源码和下载：https://github.com/Adriedfish/Vnodo-softbody
问题反馈：https://github.com/Adriedfish/Vnodo-softbody/issues
许可：CC BY-NC-SA 4.0
