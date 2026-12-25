# 电路板小助手 · 工作流站点

本目录由 `workflows/pcb-core/build_pages.py` 生成，**不要手改**。

- 线上地址：https://k1ismet.github.io/
- 纯静态工作流站点：选模板 → 看/导入原理图 → 填设计参数、挑规矩 → 在线 EDA 画板 → 照着核对清单逐条确认。
- 不依赖本机服务、不绑定任何具体工程，打开即可使用。
- 页面本体来自 `workflows/pcb-console/index.html`。
- 数据来自 `knowledge/rules/requirements/catalog.json`、`knowledge/rules/packs/*.json`、`knowledge/topics/guides/*.md`、`knowledge/templates/*.json`。
- `data/templates.json` + `data/templates/<id>.json` 是 20 套基础板模板与自动生成的原理图（SVG）；`data/packs.json` 是 5 套规则包的完整规则。
- 不含任何真实工程数据。
