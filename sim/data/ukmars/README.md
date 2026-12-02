# UKMARS 印刷循迹练习

三张原始 PDF 来自 UK Micromouse and Robotics Society 的开源赛道库，固定到提交 `a45ee8d8ee5fbc04cd8200f5ea392a497926014b`。许可文件随图纸保留。[原始仓库](https://github.com/ukmars/line-follower-courses/tree/a45ee8d8ee5fbc04cd8200f5ea392a497926014b) · [MIT 许可证](LICENSE) · [组织方的比赛规则](https://ukmars.org/contests/contest-rules/line-follower/)

| 模拟参数 | 全圈参考长度 | 在原图 10 mm 路径上独立核对的点数 | 核对点到离散参考轨迹的最大距离 |
| --- | ---: | ---: | ---: |
| `uk-test` | 3.454 m | 761 | 1.72 mm |
| `uk-2022` | 8.237 m | 1,825 | 2.52 mm |
| `uk-2024` | 12.221 m | 2,688 | 1.20 mm |

每个 `.track` 含一张每像素 1 mm 的白线反射位图和一条按序经过全圈的参考中心线。传感器只读取位图。每个探头默认按直径 3 mm 的光斑采样，白色覆盖比例达 0.30 时触发。光斑和阈值是建模假设，分别可用 `-SpotDiameterMm` 和 `-Coverage` 调整。用 `-SpotDiameterMm 0` 可单独测试点探头。轨迹计时从选定直道起步，完整走一圈回到该处，沿途有序过线。组织方实赛另设起终点计时门。

仿真允许按比例放大整张印刷图，探头间距、轮距和车身大小仍取车辆自身参数。半尺寸赛道有半径约 75 mm 的急弯，工程默认探头排前伸 85 mm。两者对入弯和连续见线的影响可用 1 倍、2 倍练习对照。此赛道仅用于连续循迹练习，2024 TI 杯 H 题使用其单独的双半圆模型。

离线重新生成地图可从项目根目录运行 `python tools/import_printed_tracks.py`，需要 PyMuPDF。程序渲染全部印刷内容，生成供裁判使用的闭合中心线，并以源 PDF 的直线及贝塞尔曲线作几何核验。运行已生成的地图只需工程原有的 C 编译器。
