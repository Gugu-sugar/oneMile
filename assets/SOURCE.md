# OneMile 手机图集

`onemile.png` 是本项目原绘的透明 RGBA 图集。机身、图标、餐品贴纸和票面来自项目内的 CSS、SVG 动效稿，未引入第三方贴图。原型及本机导出助手位于未入库的 `out/phone-flow/index.html` 与 `atlas.cjs`。游戏只依赖 PNG。

图集为 2048×1280，参考坐标为 1024×640，左上角为原点。`src/ui/phone_ui.cpp` 的 `sprite` 按参考坐标取样。运行时地图、路线、订单文字和金额由程序另绘。
