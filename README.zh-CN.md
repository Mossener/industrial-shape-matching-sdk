# 工业形状匹配 SDK

[English](README.md)

独立的 **.NET 10 / x64** 灰度形状定位 SDK。从 [CKVisionBuilder x64](https://github.com/Mossener/CKVisionBuilder-x64) 的快速方向投票后端提取，采用整数方向码投票和金字塔由粗到细搜索。

适用于刚性零件定位、元件对齐和重复目标检测，输出平移、平面旋转和统一尺度。不需要神经网络或 GPU；完整托管匹配流程可脱离 WPF、OpenCV、相机 SDK 和产品程序构建。

## 能力

- 训练一次，复用不可变模型，支持并发调用。
- 搜索位置、旋转和尺度，选择同向、反向或双向梯度极性。
- 支持模板排除掩膜、限制目标中心的搜索 ROI、多目标和重复抑制。
- 返回中心、角度、尺度、相似度和模板尺寸，进行亚像素位姿精修。
- 查看模型特征、预处理/搜索/精修耗时，支持取消和明确的输入校验。
- 在支持的硬件上使用托管 SIMD；可选不依赖 OpenCV 的小型 C++ 局部评分内核。

## 构建和验证

安装 [.NET SDK 10](https://dotnet.microsoft.com/download/dotnet/10.0)，在仓库根目录运行：

```powershell
dotnet build Industrial.ShapeMatching.slnx -c Release
dotnet run --project tests/Industrial.ShapeMatching.Tests -c Release
dotnet run --project tests/Industrial.ShapeMatching.Kernel.Tests -c Release
```

测试是带断言和退出码的控制台程序，单独执行 `dotnet test` 不会运行这些断言。可选原生内核见 [CMake 构建说明](native/README.md)。

## 调用

项目引用 `src/Industrial.ShapeMatching/Industrial.ShapeMatching.csproj`，也可以通过 `dotnet pack` 构建本地 NuGet 包。

```csharp
using Industrial.ShapeMatching;

var model = ShapeModel.Train(
    new GrayImage(templatePixels, templateWidth, templateHeight),
    new TrainingOptions { PyramidLevels = 4, EdgeThreshold = 40, MaxFeatures = 200 });

using var matcher = new ShapeMatcher(); // 跨帧保留，结束时释放。
var image = new GrayImage(scenePixels, sceneWidth, sceneHeight, stride: sceneStride);
var report = matcher.Match(image, model, new SearchOptions
{
    MinimumAngle = -180, MaximumAngle = 180,
    MinimumScale = 1, MaximumScale = 1,
    MinimumScore = 60, MaxMatches = 1,
    Threads = 4, Polarity = Polarity.Either
});

foreach (var hit in report.Matches)
    Console.WriteLine($"中心=({hit.X:F2}, {hit.Y:F2})，角度={hit.Angle:F2}°，" +
                      $"尺度={hit.Scale:F4}，得分={hit.Score:F1}");
```

`GrayImage` 构造时复制输入为独立灰度快照，原缓冲区可随后复用；步幅和起始偏移可直接传入。图像解码和快照构建在 `Match` 计时之外，完整链路测速应包含相关步骤。掩膜非零表示排除。

模板中心为 `((宽-1)/2, (高-1)/2)`；场景坐标 x 向右、y 向下，正角度顺时针，输出角度归一化到 `(-180,180]`。宽高是未缩放模板尺寸，绘制轮廓时需应用尺度。`SearchRegion` 是完整图像坐标中的半开矩形，只约束模型中心。0～100 得分是方向相似度，不是正确概率；未找到目标时返回空集合。

搜索角度端点必须在 `[-360,360]` 内，区间有序且跨度不超过 360°。尺度为 `0.05..10`，线程为 `1..16`；`MaxMatches` 和 `CandidateCount` 均为 `1..64`，候选数需覆盖请求结果数。无效参数抛出参数异常，模板无可用特征时抛出无效操作异常。详见[接口合同](docs/sdk-contract.md)。

## 示例和效果

![SDK 在实际咖啡照片上的定位输出](docs/images/coffee-result.png)

这是 Rachel Michetti 拍摄的真实照片（CC0），绿色框来自本次 SDK 的输出。示例从同一张 600 × 400 照片中学习 260 × 300 模板：已知中心 `(294.5,159.5)`，输出 `(294.328,159.550)`，角度 `-0.131°`，得分 `96.41`。它用于展示实拍图接入，不代表独立工业数据集验收。

[实拍图示例](examples/MatchImage) 使用 PGM 灰度输入，不依赖额外图像库。图像来源和许可见 [examples/data](examples/data)。[性能程序](examples/Benchmark) 将受控合成场景与实拍图场景分开，保存参数、输入哈希、硬件和计时边界。

```powershell
dotnet run --project examples/MatchImage -c Release
dotnet run --project examples/Benchmark -c Release -- --scenario synthetic --threads 4 --warmup 20 --iterations 100 --report artifacts/benchmark.json
```

实际测试数据和限制见[验证记录](docs/validation.md)。耗时受模板特征、图像尺寸、位姿范围、候选数量、线程和 CPU 影响；特定条件下的约 10 ms 不能推广为任意百万像素输入的保证。训练、解码、采集和 UI 绘制需分别计算。

## 架构和范围

[架构文章](docs/architecture.zh-CN.md) 说明学习、方向码图、候选搜索、亚像素精修和工作区复用。首版提供完整 .NET 接口；原生 C 头文件只暴露局部评分辅助函数。当前不提供完整 C ABI、厂商 `.smd` 读取、模型持久化、透视/形变匹配或相机驱动。

本次提取保留已提交算法，未包含产品胶水层的高斯重试及其他后端。噪声、弱轮廓等困难场景需要独立验收；合成图像中的像素精度不代表物理测量精度。

## 来源和许可

基线为 CKVisionBuilder x64 的 [`57800a7`](https://github.com/Mossener/CKVisionBuilder-x64/tree/57800a7a84b19ec90de9f18ac3ff210b0c418d97) 提交、方向投票后端 3；哈希和提取修改见[来源清单](src/Industrial.ShapeMatching/source-provenance.json)。

上游为依据已记录的方向投票行为独立重建的实现，不承诺与厂商二进制逐位一致；本 SDK 未使用上游产品的 line2Dup 后端。SDK 代码和示例采用 [MIT](LICENSE)，图像及依赖声明见 [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md)。
