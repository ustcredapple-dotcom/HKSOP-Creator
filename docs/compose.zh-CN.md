# 用原件定制镜架

`create-customize` 和 `compose` 走同一条原件路径。先让 Layer 选用满足条件的标准套件。有剩余偏移或预调需求的工位才交给 Creator。[原件表与机械约束](https://github.com/ustcredapple-dotcom/HKSOP-Library/blob/main/docs/mounts.zh-CN.md)列出可用型号、行程和接口。

## 生成与复核

在 Creator 根目录安装带 CAD 的版本。将环境变量设为本机**原件包**的绝对路径，目录应含 `library.json` 和 `assets/`。若已经用 Layer 关联器件库，两个命令使用同一个 `HKSOP_HOME` 即可。公开源码只含零件定义及校验值。

```sh
python -m pip install '.[cad]'
hksop-library mount-blocks
hksop-creator create-customize docs/examples/mount-wish.json M
hksop-creator verify M
hksop-library read M
```

从 Layer 传入完整结果时用 `hksop-creator compose before/result.json M --station M`。输出目录必须尚不存在，原库始终只读。未挂库、请求不完整、板孔或基准不符、指定了不兼容块时，查看 `reason`、`issues` 和 `written`。不得用自画滑台、转台、镜架或包络补齐缺件。改动过的原件记录或 STEP 无法通过校验。

## 怎样读模型

示例由 Layer 的 [三块组合工位](https://github.com/ustcredapple-dotcom/HKSOP-Layer/blob/main/docs/examples/original-controls.json)生成。模型原点位于板面柱脚中心。LX7 取原始正装或反装总成，按导轨变换滑片、端螺钉和载荷。AI21 的柱脚、下片、槽锁、上片、偏心螺钉与定位销各随自己的基准。L50 的固定臂不随俯仰转动。偏航上片接 L50 时对准相反的偏心孔。原件只做刚体变换，去掉参考板与重复的支承件。检查每件来源可读 `geometry.parts`，包括源记录、参考姿态和原实体名。

`review.step` 是装镜评审模型，`review.json` 记录项目、工位、原件、映射、实际光高及限制。Creator 重新打开 STEP，核对成员、实体有效性、形状属性、安装孔、前表面、方向、静态交叠及两条局部光束的净空。`geometry.holder_internal_overlaps` 单列导入镜架内部的名义重叠。`geometry.collisions` 列出镜片与后座、跨组件接触等实算交叠。实体候选对按两个顺序分别求交。`geometry.uncertain_contacts` 保存结果不一致或原件已知不稳定的两次读数。此项既不计为已确认干涉，也不代表有净空。勿自行按螺纹或装配关系豁免。

算例的横移为 −4.25 mm，偏航 +2.5°，俯仰 −1.5°，叠高后镜心为 87.5 mm。原中心 M4×30 会伸出滑片下方 2.6 mm。S5 后座与名义镜片也有交叠。命令成功写文件只表示完成建模。即使 `model_verified` 为真，仍须保持 `placement_allowed=false` 和 `manufacturing_released=false`。用 Layer 的 [评审回装](https://github.com/ustcredapple-dotcom/HKSOP-Layer/blob/main/docs/adjustable-modules.zh-CN.md)核对原板。
