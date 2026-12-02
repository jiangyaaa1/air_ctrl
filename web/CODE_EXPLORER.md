# 代码说明页面

启动或重启原有 Web 服务后，打开 `http://127.0.0.1:8767/code`，或者点击侧栏的“代码说明”。

页面左侧展示 `user_jhh` 的真实目录，可展开、折叠及搜索；右侧展示目录/文件作用、职责说明和文件中扫描到的函数，支持切换配套 `.c/.h`。搜索范围包含路径、主要作用和函数名。按 `/` 聚焦搜索框，按 Escape 清空搜索。

## 实现位置

| 文件 | 用途 |
| --- | --- |
| `code.html` | 独立页面及控制台导航 |
| `code.css` | 文件树和说明面板的桌面/窄屏布局 |
| `code.js` | 展开、选择、搜索、刷新、配套文件切换及路径书签 |
| `code_catalog.py` | 目录/文件中文说明、当前文件扫描和 C 函数名提取 |
| `server.py` | `/code`、静态资源及 `/api/code-tree` 只读路由 |

文件树由服务器每次请求时读取当前 `user_jhh`；新增或移动文件后点击“刷新目录”。扫描固定在该目录，跳过隐藏项和符号链接，不提供任意路径文件读取。

现有文件的职责说明维护在 `code_catalog.py` 的 `FOLDERS`、`MODULES`、`FILES` 中。未来新增文件会自动进入文件树，但要添加具体中文说明，需要更新对应映射。`FUNCTIONS` 可补充主要函数的中文用途。Python 说明映射变更后需重启服务。

“文件中的函数”和“接口与内联函数”会在每个函数名下面显示中文作用说明，覆盖当前的公开接口及文件内部辅助函数。未来新增函数尚无专门说明时会明确显示待补充提示；测试会检查当前工程中的每个函数都有具体说明。

本页面仅请求代码目录接口，不初始化板端状态轮询、不连接 OpenOCD、不修改配置或固件。

## 验证

从工程根目录执行后端测试和 JavaScript 语法检查：

```bash
python3 -m unittest discover -s tests -p 'test_code_catalog.py' -v
node --check web/code.js
```

DOM 交互测试需要本机已安装的 `jsdom`，不启动浏览器或访问设备：

```bash
python3 - <<'PY'
from pathlib import Path
import json
from web.code_catalog import build_catalog
Path('/tmp/air_ctrl_code_catalog.json').write_text(
    json.dumps(build_catalog(Path('user_jhh')), ensure_ascii=False))
PY
node tests/test_code_page.js /tmp/air_ctrl_code_catalog.json
```

覆盖目录内容、函数提取、隐藏项/符号链接过滤、HTTP 路由、Host 校验，以及前端展开/折叠、选择、搜索、配套头文件、刷新、路径书签和错误提示。
