# 电池测试台 · 双路 12 位 ADC 采样控制器（流水线优化版）

用**可综合 Verilog** 实现的单时钟、同步复位采样控制器：一颗 12 位 ADC 分时测量
电压（ch0）与电流（ch1），两路经 ready/valid 提出采样请求；ADC 一次只做一笔
转换且回报可延迟；复位后首次选通与每次换路的首笔转换结果丢弃，**同路连采不弃**；
每个受理请求恰好交付一笔有效读数，并按本路受理顺序交付；读数/通道号/valid
保持到读端握手；并满足
**“一路从提出请求到交付下一笔样本期间，另一路最多交付两笔”** 的调度公平性约束。

## 性能优化结论（相对旧版串行 FSM）

旧版 `IDLE→WAIT_DISC→WAIT_CONV→OUT→IDLE` 串行 FSM 在读端未握手前让 ADC 全程
闲置：`adc_delay=4、reader_stall=10` 时，首笔请求到第四笔读数握手需要 **100 拍**。
本版采用「紧凑转换引擎 + 每路结果 FIFO + 粘性调度 + 公平受限输出仲裁」，把该耗时
压到 **59 拍（< 70）**；新增的偏斜停收场景 5 笔有效读数在起点后 **47 拍**内交齐
（要求 ≤ 75）。默认参数综合 **648 个单元（预算 750）、0 个锁存器**。

配套 **FastAPI** 服务：在 `/docs` 页面设置 `adc_delay`、`reader_stall` 并选择
场景（`sample` 旧随仓样例 / `skew_stall` 新增偏斜停收），提交后用
**Icarus Verilog** 编译运行对应 testbench，返回逐拍握手、转换记录、各路首笔请求
提出→交付拍数、总弃样数与公平性核对。可用 **Docker Compose** 一键启动，并用
**Yosys** 完成综合、意外锁存器检查与单元面积预算核对。

---

## 1. 目录结构

```
.
├── rtl/
│   └── adc_sample_ctrl.v      # 可综合采样控制器（单时钟/同步复位，无锁存器）
├── sim/
│   ├── adc_model.v            # 延迟可配的 12 位 ADC 行为模型（仅仿真）
│   ├── tb_sample.v            # 随仓样例：两路各连续请求 2 笔 + 逐拍轨迹
│   ├── tb_asym.v              # 关键场景：非对称流量（ch0×4，ch1×2 滞后）
│   ├── tb_skew.v              # 新增偏斜停收场景（ch0×4、读端停 36 拍、ch1 起点+22 拍 1 笔）
│   └── run_sample.sh          # 命令行直接跑样例：run_sample.sh [delay] [stall]
├── app/                       # FastAPI 服务
│   ├── main.py                # 路由：/docs、POST /api/run、GET /api/run、/api/health
│   ├── models.py              # 请求参数模型（0..200，带中文说明）
│   ├── sim_runner.py          # 定位 iverilog/vvp、编译、运行、计时
│   └── traceparse.py         # 解析 @@ 行协议 → 结构化 JSON + 公平性/完整性核对
├── yosys/
│   └── synth_check.ys        # read_verilog → synth → check → write_verilog → stat
├── scripts/
│   ├── synth_check.sh         # 跑 Yosys 并调用锁存器判定
│   ├── check_latches.py      # 解析日志：$latch/$_DLATCH_* 与 latch inferred
│   ├── verify_scenarios.py   # 关键场景矩阵 + 非对称 + 综合检查，出报告
│   └── serve_local.sh        # 非 Docker 方式启动 API（自动接入 .tools 本地工具链）
├── reports/                   # 实测产物（场景 JSON/Markdown、默认响应、综合日志/网表）
├── Dockerfile
├── docker-compose.yml
├── requirements.txt
├── Makefile
├── README.md
└── DELIVERY.md                # 交付说明：做了什么 / 实测结果 / 待补项
```

## 2. RTL 接口与行为

`rtl/adc_sample_ctrl.v`，参数 `DATA_W=12`、`Q_DEPTH=4`（每路计数队列深度）。

| 端口 | 方向 | 含义 |
|---|---|---|
| `clk` / `rst` | in | 单时钟；`rst` 为**同步高有效**复位 |
| `req_valid[1:0]` | in | 两路请求 valid，bit0=电压 ch0，bit1=电流 ch1 |
| `req_ready[1:0]` | out | 两路请求 ready；`valid & ready` 同拍即受理 |
| `rd_data[11:0]` | out reg | 交付读数，握手前保持 |
| `rd_ch` | out reg | 读数通道号（0/1），握手前保持 |
| `rd_valid` | out reg | 有效读数标志，握手前保持 |
| `rd_ready` | in | 读端握手；可为任意周期反压（停顿） |
| `adc_start` | out reg | ADC 启动 strobe（单拍脉冲） |
| `adc_ch` | out reg | ADC 通道选通 |
| `adc_data[11:0]` | in | ADC 转换结果（可在启动后任意拍返回） |
| `adc_valid` | in | ADC 结果有效脉冲 |
| `discard_count` / `deliver_count` / `fsm_state` | out reg | 弃样数 / 交付数 / FSM 状态观测 |

FSM 观测编码仍为 `IDLE(0) / WAIT_DISC(1) / WAIT_CONV(2) / OUT(3)`，但内部已是
**解耦的转换引擎 + 输出仲裁**两级结构。

关键规则与优化的实现：

- **紧凑转换引擎（消除 ADC 气泡）**：引擎只有空闲/忙两态。一笔转换结果
  `adc_valid` 返回当拍，若队列还有请求则**同拍**发下一笔 `adc_start`，ADC 之间
  无空转；弃笔转换返回后立即对同一通道补发正式转换。
- **每路结果 FIFO（读端反压不再卡住 ADC）**：正式结果压入该通道的小型 FIFO
  （深度 `Q_DEPTH=4`），输出侧用独立寄存器弹出并保持到握手。读端长时间停收时
  ADC 仍可继续转换已受理请求，这是把 100 拍压到 59 拍的主因。
- **弃样判定**：`need_discard = !ever_started || (pick_ch != last_start_ch)`，
  即复位后首次选通、每次换路弃首样；**同路连采不弃**（粘性调度让同通道批量
  请求共用一次选通）。`discard_count` 硬件计数，testbench 用「首选通 + 每次换路」
  的规则派生期望值逐笔核对。
- **每请求恰好一笔、按本路顺序交付**：每路 `acc`（受理）/`srv`（调度）/`deliv`
  （交付）三个计数器；FIFO 先进先出保证同路顺序；仿真结束 `acc==srv==deliv`。
- **valid/数据/通道保持**：仅当输出槽空闲或握手上一拍才装入新读数并置
  `rd_valid=1`，数据/通道在握手前恒定（逐拍核对 0 违例）。
- **公平性（两层，保证不超过 2 且无死锁）**：
  1. *调度层 pending 领先上限*：另一路仍有未调度请求时，本路 pending 领先到 2
     即暂停调度，避免一路把转换资源占满、另一路结果 FIFO 无法排空；
  2. *输出层连续交付 run 限制*：另一路仍有已受理未交付工作时，本路最多连续交付
     2 笔，第 3 笔等待；run 只在另一路真正交付时清零，因此读端停顿/输出气泡不会
     放松该约束。两个 block 条件由同一个 run 通道决定，不可能同时成立 → 无死锁。
     实测各场景「请求→下一笔交付」区间内他路交付数最大恰为 **2**。
- **无锁存器**：所有状态寄存器在同一个 `always @(posedge clk)`、复位与各分支
  完整赋值；两个组合块（调度选择 / 输出仲裁）都有完整默认值。Yosys 综合只有门
  电路与边沿 `$_SDFF*`/`$_DFF*`，无 `$_DLATCH_*`/`$latch`，默认参数 **648 单元**
  （预算 750，见 `reports/yosys_synth.log`）。

## 3. 快速开始（Docker Compose，推荐）

```bash
docker compose up --build
# 服务启动后打开：
#   http://localhost:8000/docs        # Swagger UI，可直接填参数提交
#   http://localhost:8000/            # 中文简易表单页
#   http://localhost:8000/api/health  # 健康检查 + 工具版本
```

在 `/docs` 中执行 **POST /api/run**。请求体向后兼容：只传两个旧参数即跑旧随仓
样例（`scenario` 默认 `sample`）；新增可选字段切换偏斜停收场景。

旧请求（兼容，默认 sample 场景）：

```json
{ "adc_delay": 4, "reader_stall": 10 }
```

新增偏斜停收场景（`skew_stall`）：

```json
{ "adc_delay": 4, "scenario": "skew_stall", "skew_stall": 36 }
```

- `adc_delay`：ADC 回报延时（时钟拍，0..200，默认 4）。
- `reader_stall`：读端每次交付前的停顿（时钟拍，0..200，默认 2，仅 sample 场景）。
- `scenario`：`"sample"`（默认，旧行为）或 `"skew_stall"`（新增偏斜停收）。
- `skew_stall`：偏斜停收场景专用，读端自电压路首笔请求起停收的拍数，之后持续
  就绪（0..200，默认 36）。

`skew_stall` 场景的流量固定为：以电压路（ch0）首笔请求为起点，ch0 连提 4 笔，
电流路（ch1）在起点后第 22 拍提 1 笔；`adc_delay=4` 时 5 笔有效读数须在起点后
75 拍内交齐（实测 47 拍）。

也可以用 curl / GET（GET 同样支持 `scenario`、`skew_stall`）：

```bash
# 旧请求，响应结构不变
curl -s -X POST http://localhost:8000/api/run \
  -H 'Content-Type: application/json' \
  -d '{"adc_delay": 4, "reader_stall": 10}' | python3 -m json.tool

curl -s 'http://localhost:8000/api/run?adc_delay=4&reader_stall=2'

# 新增偏斜停收场景
curl -s -X POST http://localhost:8000/api/run \
  -H 'Content-Type: application/json' \
  -d '{"adc_delay":4,"scenario":"skew_stall","skew_stall":36}' | python3 -m json.tool

curl -s 'http://localhost:8000/api/run?scenario=skew_stall&adc_delay=4&skew_stall=36'
```

容器内同样可以跑完整关键场景套件：

```bash
docker compose run --rm adc-bench-api python3 scripts/verify_scenarios.py
```

> 镜像基于 `python:3.11-slim-bookworm`，通过 apt 安装 `iverilog`、`yosys`、
> `berkeley-abc`，并 `pip install -r requirements.txt`（FastAPI 0.115.6 /
> Uvicorn 0.34.0 / Pydantic 2.10.4，均为本机实测版本）。

## 4. 非 Docker 本地运行

需要 Icarus Verilog（`iverilog`/`vvp`）与 Python 3.11 + FastAPI 栈。
本仓库构建沙箱内没有系统级 EDA 工具，已用 Debian bookworm 官方包解压到
`.tools/eda`（Icarus 11.0、Yosys 0.23、berkeley-abc），并用 PyPI wheel 把
FastAPI 栈装到 `.tools/pylibs`；`scripts/serve_local.sh` 与 `Makefile` 会自动
接入这些路径（`.tools/` 不入库、不进镜像）。

```bash
make api                 # 等价于 bash scripts/serve_local.sh → :8000/docs
bash sim/run_sample.sh 4 2     # 直接命令行跑样例，打印 @@ 轨迹
make verify              # 关键场景矩阵 + 非对称 + Yosys 锁存检查，写 reports/
make synth               # 仅 Yosys 综合 + 锁存判定
```

## 5. API 返回内容（字段对照需求）

`POST /api/run` 返回（默认参数实测，完整样例见
`reports/sample_default_response.json`）：

- `cycle_trace[]`：**逐拍**记录。每拍含 `cycle`、`reset`、`fsm_state(_name)`、
  两路 `request{valid,ready,handshake}`、`read{valid,ready,handshake,channel,
  data_hex,data_dec}`、`adc{start,channel,valid,data}` 与计数器
  `counters{acc,served,discard_count}`。
- `handshakes.request[]`：每次请求受理 `{cycle,channel,beat}`；
  `handshakes.read[]`：每次交付握手 `{cycle,channel,data_hex,data_dec,delivery_beat}`。
- `conversions[]`：**转换记录** `{seq,channel,start_cycle,done_cycle,
  latency_cycles,discarded,data_hex,data_dec}`（弃笔 `discarded=true`）。
- `summary.first_request_latency.ch0/ch1`：各路**首笔请求**
  `request_issue_cycle`（首次 valid 拍）、`request_accept_cycle`（握手拍）、
  `first_delivery_cycle`、以及 `latency_issue_to_deliver_cycles`（题目要求的拍数）。
- `summary.discarded_total`：**总弃样数**（首选通 + 每次换路各 1；同路连采不弃，
  故随具体换路次数而定，TB 按规则派生期望值逐笔核对）。
- `summary.fairness`：逐请求配对核对 `per_request_pairs[]`（每个请求 beat 到其
  配对交付区间内另一路交付数，上限 2）、`first_request_view`、`max_other_deliveries`、
  `pass`。
- `summary.checks[]`：TB 自检 + Python 侧公平性/数据完整性/结束标记核对。
- `toolchain`：iverilog/vvp 版本、编译/运行命令、警告、耗时。

### 默认参数（delay=4, stall=2）实测时序

| 事件 | 拍 |
|---|---:|
| ch0/ch1 首笔请求提出并受理 | 6 |
| ch0 弃笔转换（复位后首次选通） | start 8 → done 13 |
| ch0 正式转换（4D2，紧凑启动下一笔） | start 14 → done 19 |
| ch1 弃笔（换路）/ 正式（9D4） | start 20 → 25 / 26 → 31 |
| ch0 第 1 笔交付（4D2） | **24** |
| ch1 第 1 笔交付（9D4） / 第 2 笔交付（9F1） | **36 / 42** |
| ch0 弃笔（换路）/ 正式（527）/ ch0 第 2 笔交付 | 38→43 / 44→49 / **54** |
| 仿真结束 | 59 |

- 各路首笔提出→交付：**ch0 = 24−6 = 18 拍；ch1 = 36−6 = 30 拍**（旧版同参数为
  17 / 34 拍且总拍数 79，本版 59 拍）。
- 总弃样 **3**（首次选通 1 + 两次换路各 1），总转换 7（3 弃 + 4 正式），交付 4。
- 公平性：每个「请求受理→本路下一笔交付」区间内他路交付数最大为 **2**（上限），
  判定通过。

### 重点优化点（delay=4, stall=10）与偏斜停收场景

- 旧版串行 FSM 在读端停收下首笔请求→第四笔读数握手要 **100 拍**；本版紧凑
  引擎 + 结果 FIFO 把它压到 **59 拍（< 70 要求）**，见
  `reports/verification_report.md` 的 `headline_d4_s10` 行。
- 新增 `skew_stall` 场景（ch0 起点连提 4 笔、读端停 36 拍后持续就绪、ch1 在
  起点后第 22 拍提 1 笔）：5 笔有效读数在起点后 **47 拍**内交齐（要求 ≤ 75），
  弃样 2（首选通 1 + 换路 1），公平性最大他路交付 = 2。

参数只改变时序不改变协议不变量：`(delay,stall)` 从 `(0,0)` 到 `(100,100)` 的矩阵中
每路交付恒等于受理、公平性最大他路交付恒为 2、无死锁（另含 20 组随机 ready 扫频
与「队列灌满再释放」最坏情况核对），首笔延迟随参数单调增大。完整表格见
[`reports/verification_report.md`](reports/verification_report.md)。

## 6. 仿真轨迹行协议

TB 在每个时钟沿（active region，即该沿实际参与握手的信号值）输出：

```
@@META adc_delay=4 reader_stall=2 n_req=2
@@CYC c=79 rst=0 st=0 v0=0 r0=1 ... dsc=4
@@ACK ch=0 cyc=6 n=1
@@CSTART seq=1 ch=0 cyc=8 disc=1
@@CDONE  seq=1 ch=0 cyc=13 disc=1 data=4c1
@@DELIVER ch=0 cyc=23 data=4d2 n=1
@@CHECK name=four_discards pass=1 detail=...
@@END result=OK cyc=79 ...
```

`app/traceparse.py` 即按此协议解析；新增场景只要复用同一协议即可被 API/脚本复用。

## 7. 验证与综合

- `python3 scripts/verify_scenarios.py`：8 组时序矩阵（含 headline d4/s10 的
  <70 拍断言）+ 非对称场景 + 新增偏斜停收场景（75 拍 deadline）+ Yosys 检查，
  全部断言通过时退出码 0，产物写入 `reports/scenario_results.json`、
  `reports/verification_report.md`、`reports/skew_result.json` 等。
- 额外健壮性核对（开发期 testbench，非随仓 API 场景）：20 组随机 `rd_ready`
  扫频（delay 0..100）与「两路队列灌满、读区长时间不就绪再释放」最坏情况，
  全部正常排空、计数守恒、**无死锁**。
- `bash scripts/synth_check.sh`：Yosys 0.23 `synth`（含 ABC）+ `check`，
  日志 `reports/yosys_synth.log`，网表 `reports/adc_sample_ctrl_synth.v`；
  `scripts/check_latches.py` 对日志做锁存器判定并核对**单元面积预算（默认 750）**。
  已用故意写的组合不完整赋值（`always @(*) if(en) q=d;`）做负对照，检查器能正确
  报出 `$_DLATCH_P_` 并失败。
- 本设计综合结果（默认 `DATA_W=12, Q_DEPTH=4`）：**648 个单元（预算 750）**，
  全部为组合门 + 边沿触发器（`$_SDFF*`/`$_DFF*`，共 186 个），
  **0 个锁存器单元**，`check` 报告 0 problems。

## 8. 已知边界

- API 参数范围限制为 0..200；TB 内置看门狗（极端组合 delay=100/stall=100
  实测 829 拍，余量充足）。
- 读端停顿在 sample 场景建模为“每次 valid 就绪后等待 N 拍再给一个周期 ready”的
  确定性反压；skew_stall 场景为“起点后停收固定拍数再持续就绪”。随机/任意 ready
  波形由开发期随机扫频 testbench 覆盖：轨迹与公平性核对基于实际握手，任何 ready
  模式下 RTL 的保持、公平与无死锁语义都成立。
- 构建沙箱本身没有 Docker 守护进程，故未在本机执行 `docker compose up`；
  已用独立 Compose 二进制通过 `docker compose config` 校验，并在同一 Debian 12 /
  Python 3.11 环境中用与 Dockerfile 相同的包版本完成全部仿真、综合与 HTTP 实测。
  详见 [`DELIVERY.md`](DELIVERY.md)。
