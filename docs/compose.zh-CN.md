# 把待制工位组合成可回装的器件

`compose` 处理一个 `HKSOP-MountWish/1`，每次生成一个独立目录。目录只有 `module.step` 和 `mapping.json`。把二者一起交回 Layer，原光路的工位名、相邻光束和安装基准都保留。

## 先做一个镜位

在 Creator 仓库根目录使用 Python 3.12 和空的输出目录名。

```sh
python -m pip install '.[cad]'
hksop-library mount-blocks
hksop-creator compose docs/examples/mount-wish.json M
hksop-creator verify M
hksop-library read M
```

[这份待制项](examples/mount-wish.json)来自 Layer 的[单镜例子](https://github.com/ustcredapple-dotcom/HKSOP-Layer/blob/main/docs/examples/adjustable-mirror.json)。也可以直接读取 Layer 的 `layout` 导出目录中的 `result.json`。有多个待制工位时用 `hksop-creator compose start/result.json M --station M`。已有目录受保护。遇到 `unknown` 和 `written=false`，查看 `reason` 或 `issues`，补齐需求后再做。排板本身失败时，先处理冲突。

示例中，底座中心为 (112.5, 100) mm，镜面中心必须在 (108.25, 100, 62.5) mm。零位法向方位角 −45°。Creator 按两条三维传播向量找镜面法向，按安装基准算位移。底座 Foot50 上依次装 SlideX7、Turn10、支承叉 Trunnion、Tilt8 和 Front25 镜坯。板面 Y 无需补偿，因此省去 Y 滑台。镜面中心距偏航台顶面 34.5 mm。

| 轴 | 机械预调量 | 输入要求的剩余量 | 实际名义余量 | 自零位起的名义圈数 |
| --- | ---: | ---: | ---: | ---: |
| SlideX7 | −4.25 mm | 0.5 mm | 2.75 mm | −8.5 |
| Turn10 | +2.5° | 1° | 7.5° | +1.04786 |
| Tilt8 | −1.5° | 1° | 6.5° | +0.62846 |

圈数按从螺杆头看逆时针为正。名义导程 0.5 mm/圈。滑台螺杆随台面移动。转动块的螺杆轴向固定，螺母带销钉在半径方向的槽中滑动，力臂为 12 mm。偏航螺母移动 −12 tan(偏航)，俯仰螺母移动 +12 tan(俯仰)，单位 mm。螺杆圈数与该螺母位移符号相反。螺纹以圆柱包络表示，圈数用于设计复算。实际设备仍需测导程、零位、方向、负载和回差。

## 复核和交回

1. [Library 的映射](https://github.com/ustcredapple-dotcom/HKSOP-Library/blob/main/docs/mounts.zh-CN.md)给出行程、接口、板孔、光高和位姿。查看 `document.meta.mount.wish`、`solution.settings` 和 `solution.blocks`。只有非零、指定保留或有预留要求的轴会进入组合。
2. Creator 生成分件装配，按 STEP 读出的孔位、表面中心和法向反推读数。复核实体名称、尺寸、体积、静态干涉、接触连通性和镜架两侧各 300 mm 的局部通光包络。光学坯件仅在自己的通光检查中豁免。
3. 用原始排板请求运行 `hksop layout 原图.json --module M --bundle returned`。还有其他工位时逐个加入 `--module`。完整流程见 [Layer 双工位回装](https://github.com/ustcredapple-dotcom/HKSOP-Layer/blob/main/docs/adjustable-modules.zh-CN.md)。在 Layer 上复核总装和邻近光束，保留 `verification.json`。

这些是新设计的手动预调组件，证据等级为 `nominal`。目录中受阻的 AI21 和 L50 仍不可用。透射坯件只支持中心主光线直通。光焦度、偏振、镀膜、保持结构、锁紧、工具空间、带载行程和运动干涉都需另验。代码不自动登记标准件，也不放行加工。
