# HKSOP Creator

[按套件 ID 自动下载和装配](https://github.com/ustcredapple-dotcom/HKSOP-Library/tree/main/engineering/assemblies) · [从四个仓库开始](https://github.com/ustcredapple-dotcom/HKSOP-Layer/blob/main/docs/kits.zh-CN.md)

**一个模块交付两个文件。** `module.step` 保存完整装配，`mapping.json` 保存 HKSOP/0.7 端口、映射、约束、安装基准、光高、控制属性和 STEP 摘要。日常布局可以把它当作一个器件。映射内部可以保留嵌套图，装调时再展开。

![两镜模块的 STEP 投影与名义光轴](docs/teaching-view.png)

## 从 Layer 的待制工位生成可调组件

Layer 发起实体设计时会自动调用 [批量交接](docs/compose.zh-CN.md#从-layer-接收整批工位)，每个缺口都必须有答案。已有原件能组合时，Creator 自动完成 STEP 导出和实际读回复核。其余工位保留为带原因的设计任务。一个工位缺数据不影响其他工位回传。

需要单独复核某一镜架时，用 `hksop-creator create-customize start/result.json M --station M` 创建原件评审模型，再用 `hksop-creator verify M`。`compose` 是同一入口。必须挂接精确匹配的原件库。按 [Library 定义的机构](docs/compose.zh-CN.md)组合 LX7、AI21 和 L50，交付 `review.step` 与 `review.json`。装镜干涉、光高误差及未验证接口都保留，禁止当作已安装模块。

## 生成可重放的教学装配

```sh
python3 -m pip install '.[cad]'
hksop-creator demo Pair625
hksop-creator demo Pair750 --height 75
hksop-creator verify Pair625
hksop-library read Pair625
python3 -B -m unittest discover -s tests -v
```

左端沿 +Y 入射，第一面镜转向 +X，经过 100 mm 到达第二面镜，沿 +Y 出射。两个镜面中心分别位于局部坐标 (−50, 0) 和 (50, 0) mm。62.5 mm 与 75 mm 各有独立 ID、立柱、STEP 和映射。四个安装孔坐标落在 12.5 mm 网格上。

![完整 CAD 的正交俯视图，橙线为名义光轴](docs/plan.png)

[教学配方](hksop_creator/pair.json) 以局部展开坐标表达四个控制轴和四个输出量。两镜间距确定位置对第一块镜子转角的响应。镜架与调节钮为教学简模，未建立真实螺纹、弹性预紧、回差、额定载荷或运动扫掠模型。示例并非供应商实物，不能用于加工。

## 封装自己的器件

```sh
hksop-creator pack recipe.json assembly.step MyModule
hksop-creator verify MyModule
hksop-library read MyModule | hksop trace
```

最后一条还需安装 [Layer](https://github.com/ustcredapple-dotcom/HKSOP-Layer)。目录已存在时停止，避免覆盖手头的版本。创建期间先在临时目录完成检查，然后一次提交两份文件。

| 配方字段 | 内容 |
| --- | --- |
| `mapping` | HKSOP/0.7 源图，或使用命名行列的 HKSOP-Matrix/1 |
| `models` | 源图需加载的模型列表，例如 `["bench@1"]`。纯矩阵使用空数组 |
| `revision`、`evidence` | 版本字符串和证据标签。教学、名义、测量三种标签由作者声明 |
| `layout` | 光高、XY 包络、外端口基准和传播方向、安装孔、是否电动。详见[模块契约](https://github.com/ustcredapple-dotcom/HKSOP-Library/blob/main/docs/module.md) |

Creator 用 Open CASCADE 读回 STEP，检查传输根、闭合实体、正体积、装配底面和 XY 包络，并用 Library 复核映射和文件绑定。示例回归测试还单独检查两片镜的标称平面、反射方向、孔位、实体相交体积和垂直工具通道。对用户导入的任意 STEP，真实光学面和孔位仍需用对应实物证据核验。Creator 不向远端上传文件，所有输出都保留制造待验状态。

## 排板所需的安装信息

普通模块采用平面端口。可调组件单独声明三维传播向量和前表面基准，回装时还要核对原工位与需求摘要。

`layout` 的安装孔与光学端口使用同一个局部坐标系。交付前核对孔相对基准的位置、光学端口相对基准的偏移、真实光高以及占用范围。新模块与既有 HKsop 套件遵守同一落孔原则。固定孔按所选板型的首孔、孔距和可用孔表核对，连续微调量单独保留。示例采用 12.5 mm 的基准间距。不能用光学中心到邻近孔的距离替换真实底座孔型，也不能将非零端口偏移清零。

## 四个项目怎样分工

| 项目 | 它负责回答的问题 | 交给下游的内容 |
| --- | --- | --- |
| [Language](https://github.com/ustcredapple-dotcom/HKSOP-Language) | 给定的输入、输出和约束能否同时成立？ | 带单位的 V/F/C、组合、正算、反求与证据 |
| [Library](https://github.com/ustcredapple-dotcom/HKSOP-Library) | 有什么器件？它暴露什么端口和可调能力？ | 型号、模型、工作范围、证据等级、模块读取接口 |
| [Creator](https://github.com/ustcredapple-dotcom/HKSOP-Creator) | 如何把一个新器件交付成可复用模块？ | 一份完整 STEP 和一份与之绑定的映射 JSON |
| [Layer](https://github.com/ustcredapple-dotcom/HKSOP-Layer) | 如何把需求变成能检查的俯视布局？ | 候选选择、光路连接、工程规范、摆放、复核和图纸 |

[Planner](https://github.com/ustcredapple-dotcom/HKSOP-Planner) 独立处理上游空间规划，给出台面和接口条件。已有明确边界时，直接从 Layer 开始。现有模块足够时，无需重新运行 Creator。

依赖方向为 `Library → Language`、`Creator → Library + Language`、`Layer → Library + Language`。Creator 与 Layer 通过模块文件交接，Layer 调用已封装的模块，内部旋钮需要追查时沿原始图展开。

Build and verify a compact, portable optical module. STEP generation and validation use the optional CAD dependency. See [LICENSE](LICENSE).

## 检查独立 STEP 和制作占位

安装 CAD 扩展后，可以在不改变任何模块或原件的情况下检查自制件，或用获准使用的 STEP 测量名义外形。

```sh
hksop-creator inspect-step part.step
hksop-creator envelope review-boxes assembly.step
```

第一条读回独立实体、体积和边界。第二条使用新的目录，按输入的 SHA-256 命名文件。它在每个实体自身的坐标系内将外形尺寸向外取到 0.1 mm，以新建长方体保留各自位置。开放曲面或超过 512 个实体时只输出一个整体盒。生成后核对实体数和整体边界，再返回输入、输出校验值。输入存在未能传入的根时保留错误。批处理中任何一件失败都返回非零状态。

文件供占地审阅，缺少孔、接合面、内部空腔及光学面。不能作为安装依据或原始 STEP 使用。包含物料关系和厂家获取地址的实例见 [Library 工程目录](https://github.com/ustcredapple-dotcom/HKSOP-Library/tree/main/engineering)。

## HX1 支架改件与安装五金

`assemble-kits` 默认从 [Library 安装表](https://github.com/ustcredapple-dotcom/HKSOP-Library/tree/main/engineering/fittings) 读取安装实例。现行 STEP 按改制支架、加长杆、重定位后的厂家电机和可定位的紧固件生成。核对 report.json 的 fittings 字段，按接收母板的有效牙深确定最终长度。部件的几何读回检查与实际装配验收分开。

```sh
lib=../HKSOP-Library/engineering
hksop-creator assemble-kits hx uma1-r10-mt-am1s5-h2-45 --root "$lib" --cache stock
hksop-creator check-fittings hx --root "$lib" --all-parts
hksop verify hx --kits "$lib"
```

待复核的装配会返回状态码 1，同时保留结果。需要节省磁盘空间时用 --compress-step，每套保留一个独立的无损 ZIP。读取时同时校验包和其中的 STEP。check-fittings 逐个比较新增五金和邻件，先用外接边界排除分离件，再核实体。螺杆在已指定接收件内的名义交集单列，仍需核实攻丝和有效牙深。没有接收实体时无法验证配合。

开发新修订时使用 plan-fittings 在新目录生成几何与安装位置。采用经核对的板面通孔、接触面、锚孔及装配记录。pack-fittings 按输入目录顺序选择每个工位的第一份有效记录，检查用量和原件后生成新的装配资料目录。安装表只发布自制件与变换，厂家原件保留在使用者缓存中。
