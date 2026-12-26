# PCB 设计小助手

本目录由 `workflows/pcb-core/build_pages.py` 生成，**不要手改**。

- 线上地址：https://k1ismet.github.io/
- 选模板或写方案 → 在页面内生成原理图、检查结果和本地自动设计包，在线 EDA 里画布局布线 → 查元件、看原理图或导入已有工程 → 按核对清单逐条确认。
- 不依赖本机服务、不绑定任何具体工程，打开即可使用。
- 页面本体来自 `workflows/pcb-console/index.html`。
- 数据来自 `knowledge/rules/requirements/catalog.json`、`knowledge/rules/packs/*.json`、`knowledge/topics/guides/*.md`、`knowledge/templates/*.json`、`knowledge/components/components.json`。
- `data/templates.json` + `data/templates/<id>.json` 是 24 套基础板模板与自动生成的原理图（SVG）；`data/components.json` 是元件库（3257 个器件）；`data/packs.json` 是 5 套规则包的完整规则。
- `data/ready_boards.json` + `data/board_images/` 是 23 块成熟板（含 Gerber 与实物/参考图）；`data/sim/` 是页内电路仿真案例与浏览器端仿真引擎。
- `data/samples/` 是 3 套从需求到打板文件的完整样板交付包（zip + 原理图 + 检查/成本估算）。
- 不含任何真实工程数据。
