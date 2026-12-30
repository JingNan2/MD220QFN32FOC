# JLinkScope — 非侵入式实时示波器（原理同 SEGGER J-Scope）

## 原理（为什么叫“非侵入”）
- **固件完全零改动**：不需要 RTT、不需要在代码里加打印或环形缓冲，编译出的 hex 与原版一模一样。
- **J-Link 后台 SWD 读内存（AHB-AP）**：PC 通过 `JLink_x64.dll` 直接读目标芯片 SRAM 变量（和 J-Scope 非 HSS 模式同一原理），**CPU 不暂停、MCU 不复位、不打断 FOC 控制时序**。
- **变量符号自动解析**：用 ARMCC 自带 `fromelf -g` 解析 `.axf` 的 DWARF 调试信息，自动拿到全部全局/静态变量地址、结构体成员偏移、位宽与有无符号（例如 `g_il.iq`、`g_spd.speed_fb_rpm`、`s_angle_q16`）。
- **按连续内存块合并读取 + 固定节拍调度**：把相邻变量合并成少量连续块一次读回（每次块读固定 USB 开销约 0.6ms），用单调时钟精确排定每个采样点，并记录**每一帧的真实时间戳**，避免 LKScope 那种时间不均匀与混叠。

## 怎么用（重要顺序）
1. **关闭占用 J-Link 的软件**：LKScope、Keil 的 Debug 会话（进入过 Debug 的要退出 Debug 回到普通编辑模式）、官方 J-Scope。J-Link 同一时刻只能被一个软件独占连接。
2. 确认 `.axf` 路径（默认指向本工程 `MDK-ARM/Objects/HallFOC_MD220.axf`，改了代码重新编译后会自动解析新地址）。
3. 双击 **`start_jscope.bat`**（自动查找带 `tkinter + numpy + matplotlib` 的 Python，跳过微软商店占位 `python.exe`；启动失败会停在窗口显示原因，不再闪退）。
4. 点 **「连接 J-Link」**（不会复位电机）。
5. 点左侧 **「一键电机观测预设」**（如 `Id/Iq 与给定`），再点 **「▶ 开始采样」**。

## 采样率与混叠（实用建议）
PC 端 SWD 块读瓶颈在 USB 往返开销，实测（本机 + J-Link）：
- **4 个电流变量（`g_il.id/iq/id_ref/iq_ref` 连续 12B）**：实测约 **1000 Hz**，间隔抖动标准差约 0.06ms。
- 7~10 个分散变量（2~3 个内存块）：自动档通常选 **300~500 Hz**。

看不同信号的建议：
- **`Id / Iq` 电流环调试**：`id`、`iq` 在旋转坐标系下是**直流量**，400~1000Hz 采样非常干净，不会出现正弦混叠。
- **相电流 `iu / iv` 交流波形**：只选 `iu/iv` 两个变量（同处连续 4 字节）→ 采样率最高（800Hz 以上）。1600rpm 电频率 53.3Hz，每周期约 15 个点，波形清晰。千万不要在只 300Hz 时指望看清 50Hz 以上的高频纹波。

## 功能说明
1. **符号浏览器**：支持按名字搜索、按前缀（`g_il.`、`g_spd.`、`g_board.`）过滤，双击或点按钮加入通道。
2. **通道设置**：选中通道后双击（或用编辑栏）修改：
   - **倍率 / 偏移 / 单位**：如 `id/iq/iu/iv` 已默认按 `409.6 counts/A` 换算为安培（A），可改回 `倍率=1、单位留空` 看原始 counts；
   - **分组（1~4）**：同组曲线画在同一个子图里（如 `iq` 与 `iq_ref` 放组 1 对比跟随），最多 4 个纵向子图共享时间轴。
3. **显示模式**：「分组显示」或「全部叠加」（所有曲线画一起自动量程，方便看相位差）。
4. **暂停显示**：只暂停屏幕刷新，**后台采集和录制照常进行**，不会丢数据。光标：左键放 A、右键放 B、中键清除，下方显示 `Δt` 和各通道 `A/B/Δ` 读数。
5. **触发捕获**（J-Scope/示波器式单次抓波形）：
   - 勾选「启用触发」，选触发源通道、条件（上升沿/下降沿/高于/低于阈值）、**阈值填原始值**（可先看通道实时数值照着填）；
   - 设置捕获窗口（如 1s/2s）与预触发比例（默认 30%，即触发点前有 30% 波形、后有 70%）；
   - 点「布防触发并开始」，触发后自动冻结，横轴 `0` 为精确触发时刻，方便抓：
     - `fault_code` 从 0 变为非 0（抓过流/故障瞬间电流电压现场）；
     - `iq` 上升沿超阈值（抓转矩突变/堵转）；
     - 启动时 `iq` 或状态变量的上升沿（抓 IF_RUN → HALL_LOCK 切换过程）。
   - 触发源是 `systick_ms` 之类的单增计数时，阈值应填“当前值 + 偏移”（拿当前值再往前填）。
6. **电机控制（写变量）**：直接 SWD 写 `spd_ref`（目标转速 rpm）和 `run_req`（1 启动 / 0 停机）。首次写入会弹安全确认框。**电机运转时修改参数请注意安全**。
7. **录制 / 导出 / 回放**：
   - 「录制 CSV」：长时间连续存盘，格式为 `t_s, seq, 变量1, 变量2...`（精确秒时间戳 + 原始整数值，方便后续用 Python/pandas 分析）。录制的是**原始值**，回放时也按原始值显示（可用倍率换算）。
   - 「导出缓冲 CSV」：把内存里当前保留的最近波形直接存成文件（哪怕异常发生前忘了点录制也能事后导出）。
   - 「回放」：既能回放本软件 CSV，也能回放 LKScope 的旧 `data.txt`（旧文件无时间列时横轴显示样本序号，不伪造时间）。

## 命令行抓数（不用开界面）
```bash
C:\Python312\python.exe capture.py --preset currents --seconds 10 --out cur.csv
C:\Python312\python.exe capture.py --vars g_board.iu,g_board.iv --rate 1000 --seconds 5 --out phase.csv
```

## 换电脑/跨设备使用
- `.axf` 默认按相对路径定位 `../../MDK-ARM/Objects/HallFOC_MD220.axf`，换电脑无需修改。
- `fromelf.exe` 自动查找顺序：环境变量 `FROMELF_EXE` → 系统 PATH → `D:\Soft\Keil` / `C:\Keil_v5` / `D:\Keil_v5` / 常见 Program Files Keil 目录。Keil 装在别处时设置用户环境变量 `FROMELF_EXE` 指向 `fromelf.exe` 全路径。
- `JLink_x64.dll` 自动查找顺序：环境变量 `JLINK_DLL` → `D:\Soft\J-Link\*` → `C:\Program Files\SEGGER\JLink*`。驱动装在别处时设置环境变量 `JLINK_DLL`。
- `start_jscope.bat` 查找顺序：环境变量 `PYTHON_EXE` → `C:\Python312\python.exe` → `%LOCALAPPDATA%\Programs\Python\Python312\python.exe`（官方安装包“仅当前用户”默认位置，Python313/311 同理）→ `py -3` 启动器 → PATH 中除 `WindowsApps` 商店占位符以外且能通过 `import tkinter, numpy, matplotlib` 的 `python`。找不到或运行报错都会 `pause` 保持窗口打开。也可用 `start_jscope.bat --selftest` 做无硬件自检。

## 排错
- **连接失败/提示占用**：关闭 LKScope、Keil Debug、J-Scope 后重试。
- **数值看着不对/全 0 或乱跳**：检查加载的 `.axf` 是否就是当前板子里跑的固件版本（每次重新编译并烧录后，点一下「载入符号」刷新变量地址）。
- **采样率比设定低或超拍数增加**：说明当前 USB 负载较重，减少同时勾选的通道数或手动选更低一档采样率（界面「估算采样上限」给了参考）。

---

## Web 版 JLinkScope（推荐用于 AI AUTO 联调）

启动：双击 `start_web_scope.bat`（可加参数 `--ai-auto` 启动即开 AI AUTO 开关、`--lan` 允许手机/局域网设备**只读**看波形、`--port 8766` 指定端口）。默认地址 `http://127.0.0.1:8766`。

### AI AUTO 开关与权限
- 顶栏 **AI AUTO 调试** 开关：
  - 关闭时：AI 仍能读状态、摆变量、启停采样、抓快照统计（不影响电机安全）；**不能写任何变量**（接口返回 403 `AI AUTO 调试开关未开启`）。
  - 开启时：AI 可以直接通过 HTTP `/api/ai` 自动连接 J-Link、摆放分组子图与自定义标题、写 `spd_ref`/`run_req` 及任意 RAM 变量。界面右上角实时滚动显示「AI 最近操作」。
- 局域网访问（`--lan` 开启时）：非本机回环 IP 一律只读，`/api/ui` 与 `/api/ai` 均拒绝写操作。手机/平板可用 `http://<电脑局域网IP>:8766` 看实时曲线。

### 界面拉伸、缩放与多窗口多开
- **拉伸**：每张子图下边框拖拽把手可上下拉伸子图高度（双击复位，按视图记忆）；侧栏与波形区之间的竖分隔条可左右拖动调宽（双击复位）；顶栏「☰ 侧栏」可收起控制栏腾给波形。
- **缩放**：顶栏 `－ / 100% / ＋ / 全屏` 控件缩放整个界面（60%~200%），支持 `Ctrl+滚轮` 和 `Ctrl + +/- / 0`。鼠标放在波形上滚普通滚轮缩放时间窗口（实时模式切 TIME/DIV 档位；回放/冻结模式以鼠标为锚点缩放 X 轴），双击波形复原，且回放缩放不会被定时刷新重置。
- **子页面多开 / 同一页放多个示波器**：URL 参数 `?view=<id>` 指定视图身份（加 `&embed=1` 为紧凑嵌入样式；`&popup=1` 为独立示波器精简界面）。
  - 「＋ 新窗口」弹出独立浏览器窗口（默认复制当前波形布局），可直接拖到其他显示器或缩小网页平铺。
  - **单张子图直接拖出**：按住子图标题左侧的「⠿ 拖出」手柄，移动后松开即生成只含该子图的独立窗口，并从原页移走；按住 **Ctrl** 拖动则保留原图、复制出去。标题栏「独立窗口」按钮始终执行复制。实时波形与 16kHz 快照/CSV 回放均可拖出，波形配置和回放数据一起克隆。
  - 「拼盘 单页 / 2格 / 4格」在本页内用 iframe 嵌入 2 或 4 个完整独立示波器；内嵌视图上的「弹出窗口」可再把它弹成独立大窗口。
  - 后端按视图隔离 `channels/group_titles/window_s/disp_mode/mode(replay)`；J-Link 硬件采样自动取所有活跃 live 视图（20s 内轮询）的通道**并集**，一个窗口回放 CSV 不影响其他窗口看实时；「冻结画面」按钮只暂停本窗口画面刷新。每个窗口的高度/缩放/侧栏宽度按 `view_id` 分别存在 localStorage。
  - AI 接口 `/api/ai` 支持在 `args.view_id` 指定子窗口（不传默认 `main` 主视图），`batch` 子指令自动继承顶层 `view_id`。
- **底层并发修复**：`jlink_io.py` 的 `_run_sampling_session` 之前遇到中途 `start_sampling` 换通道时不会退出旧会话，导致新 `worker.names` 标签配旧数据块串列。现已给 live 批次附带会话通道列表与 `_sess_gen`，配置变更立即重开会话，过期批次由 `web_server.py` 泵线程直接丢弃。

### 工作台、在线调参与 Keil 一键构建
- 左侧分为 **通道 / 调参 / 采集 / 工程** 四页，避免全部控制项堆在一个长侧栏；顶栏保留转速写入、启动、停机和「编译并烧录」快捷入口。
- **调参台**：按运行、电流环、霍尔角度、校准分组显示当前值；支持搜索、收藏、步进 ±、回车单项写入、批量写入修改、加入波形、任意 AXF 变量、JSON 导入/导出。修改仅写 MCU RAM，掉电不保存；霍尔顺序/零偏等需要固化的参数仍使用「霍尔自学习 / 补偿」页的 Flash 保存功能。
- **工程页**：支持增量编译、全部重建、仅烧录、编译并烧录、重建并烧录，显示阶段、百分比和完整 UV4 日志。UV4 路径、`.uvprojx` 工程和 Target 可在页面修改，保存于 `.web_build_config.json`。
- 烧录安全流程：先完成编译 → 连接并写 `run_req=0` → 等 MOE 关闭且转速 ≤20rpm → 停采样并释放 J-Link → UV4 烧录 → 重载 AXF 符号并重连。默认保持停机；只有勾选「恢复原运行状态」才恢复烧录前的 `spd_ref/run_req`。
- 对应 `/api/ui` 命令：`build_status`、`build_config`、`build_start(action=build/rebuild/flash/build_flash/rebuild_flash)`、`build_cancel`、`clone_view`。AI 通过 `/api/ai` 调用构建命令仍需开启 AI AUTO；局域网客户端不能执行。


### AI 调用接口（供 AI Agent 使用）
所有 AI 操作都发给正在运行的 Web 服务进程（J-Link 由 Web 服务独占持有，AI 不要自己另开 `JLinkLowLevel` 连接，否则抢不到设备）：

- 命令行客户端（自动读 `.web_endpoint.json` 找端口）：
  - `python ai_web.py ping`
  - `python ai_web.py batch -`（从 stdin 传 JSON：`{"commands":[{"cmd":"connect"},{"cmd":"set_channels","args":{...}}]}`）
  - `python ai_web.py snapshot '{"seconds":2.0}'`（返回各通道最近 N 秒 min/max/mean/std + 电机故障状态）
  - `python ai_web.py write '{"writes":{"spd_ref":2000}}'`
- 支持指令：`ping / connect / disconnect / load_symbols / set_channels / set_view / start / stop / clear_wave / read / write / snapshot / arm_trigger / replay / back_to_live / batch`。
- 其他 HTTP 端点：`GET /api/state`、`GET /api/poll?after=&epoch=&win=`、`GET /api/motor`、`GET /api/symbols?q=`、`GET /api/export.csv`、`GET /api/csv_files`、`POST /api/ui`（网页按钮用，`write` 不要求 AI AUTO 开关但要求本机访问）。

### 环境注意事项（实测踩坑）
- 若 `fromelf.exe` 在 `-o 临时文件` 模式返回 `rc=5`（例如某些沙箱策略下多层拉起的进程），`axf_symbols.py` 已加自动回退到 `fromelf -g` stdout 捕获模式；若仍失败，优先直接运行 Python `web_server.py`（不要多层包 cmd/bat）。
- 原 Tk 桌面版 `start_jscope.bat` 也新增了顶栏「AI AUTO 调试」开关（本地 socket 桥接 `ai_bridge.py` + `ai_client.py`），可继续作为桌面备用。
