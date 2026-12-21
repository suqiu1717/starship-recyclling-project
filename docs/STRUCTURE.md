# 目录与文件规约

适用范围：星舰 / Super Heavy 自动回收项目。运行时的 `0:/` 就是本目录
（`Kerbal Space Program/Ships/Script/`）。本文只规定“东西放哪里”，不规定飞控算法。

## 目录树

```text
0:/
├─ boot/                 # 启动/入口：扁平，每 CPU/任务一个（当前 ltslanding.ks）
├─ main/                 # 主程序：状态机、调度、安全/中止
├─ guidance/             # 飞控阶段：landing.ks（翻转+末段）、reentry.ks（再入预测-校正）、transition.ks（entry 后衔接）、lowalt.ks（35km→600m）
├─ predict/              # 预测：统一接口 + TR 封装 + 3DOF/FAR 积分器
├─ lib/                  # 公共库：无加载副作用的函数/常量
├─ data/                 # 测量值/预设/站点/气动表（不是可调参数）
├─ tools/                # 标定/测试/分析，不参与飞行
├─ logs/                 # 运行生成的日志/遥测
├─ docs/                 # 文档（kOS 不加载）
└─ archive/              # 旧版本/.ksm/废弃脚本（不加载）
```

## 职责边界

| 目录 | 放什么 | 不放什么 |
|---|---|---|
| `boot/` | 每个 CPU/任务一个入口：`GLOBAL <PROFILE>_PARAMS IS LEXICON(...)`、钩子函数、`RUNPATH` 到主程序（当前 `boot/ltslanding.ks`） | 飞控逻辑、共享参数文件、子目录 |
| `main/` | 顶层状态机（等待分离→boostback→entry→aero→terminal→结束）、阶段结果处理、中止/兜底 | 具体制导算法、发动机/几何细节 |
| `guidance/` | 每个飞行阶段的闭环控制（`landing.ks` 翻转+末段，`reentry.ks` 再入预测-校正+姿态闭环，`transition.ks` entry 后衔接段，`lowalt.ks` 35km→600m 低空段），入参为 `params`，返回结果 | 参数定义、公共数学、预测器实现 |
| `predict/` | 统一预测接口；解析解、积分器、可选 addon 封装都实现同一接口 | 直接锁油门/姿态、阶段调度 |
| `lib/` | 数学、轨道/地理、发动机/部件、控制、HUD/日志等无状态工具 | 飞船参数、任务阶段状态、加载时查询 `SHIP` |
| `data/` | 探针标定结果、站点坐标、气动表、下降剖面等**数据** | 可调飞行参数（归 boot）、代码逻辑 |
| `tools/` | 标定探针、台架测试、宿主机分析；不进入飞控加载链。再入控制用 `rcp.ks`（hold/flight/transition/lowalt，LOCK STEERING）和应急 `rcp_release.ks`；`lib/ctl_wing.ks` 仅旧探针/历史使用 | 飞行会调用的模块 |
| `logs/` | `LOG ... TO 0:/logs/...` 生成的文件、探针日志、飞行遥测 | 源码、文档 |
| `docs/` | 结构规约、参数表、飞行记录 | 运行时代码 |
| `archive/` | 旧版本、`COMPILE` 产生的 `.ksm`、废弃脚本 | 当前飞控加载的文件 |

## 归属规则

1. **boot 拥有参数**：每个 CPU 的 boot 文件定义自己的参数 lexicon。不要建
   `config/` 或共享的 `params.ks`；不同 profile 的覆盖关系会变得不可追踪。
2. **data 只放数据**：探针测得的发动机模式/推力、站点坐标、气动表、下降剖面。
   同一份数据可以被多个 boot 引用，但不要在这里放“可以现场调的增益”。
3. **lib / predict / guidance 无加载副作用**：文件最外层只定义函数/常量；不
   `LOCK`、不查 `SHIP`、不写文件。需要初始化就提供显式的 `*_init()`。
4. **main 只做调度**：阶段内部的闭环控制在 `guidance/`；`main/` 负责顺序、
   结果判定、中止和日志。
5. **tools 不进入飞控加载链**：探针/测试可以 `RUNPATH` 库文件，但 boot/main
   不得 `RUNPATH` `tools/` 下的任何文件。

## 命名与命名空间

- 路径/文件名：ASCII、小写、`snake_case`；不用空格和中文路径。注释和 HUD 文案
  可以是中文（脚本按 UTF-8 读取）。
- kOS 的一个 CPU 共用一个大小写不敏感命名空间。函数和全局量不能同名；全局量
  用大写，函数用小写。
- 建议前缀：`sh_`（载具/硬件适配）、`main_`（调度）、`gd_`（制导阶段）、
  `pr_`（预测）、`math_`/`orbit_`/`eng_`/`ctl_`/`hud_`（公共库域前缀）。
- **新脚本文件名用短角色前缀**，不要把描述和版本号堆进文件名：例如
  `rcp.ks`（再入控制探针）、`rcp_release.ks`、`rcp_flap.ks`；
  不要 `reentry_control_probe_v11.ks` 这种长名。版本/迭代号写进脚本内的
  `RCP_BUILD`/`RNT_BUILD`/`GTR_BUILD` 标记，运行时用 `ctlBuild=`/`gtrBuild=` 核对。
- 避开内置名：`r`、`v`、`list`、`pidloop`、`ship`、`time`、`heading` 等。

## 加载顺序

由 `main/executive.ks` 统一负责：

```text
lib/ → predict/ → guidance/ → 定义并运行状态机
```

boot 只定义参数/钩子，然后 `RUNPATH("0:/main/executive.ks")`。库文件用
`RUNONCEPATH`，入口用 `RUNPATH`。所有路径写 `0:/...` 绝对路径，不用 `./`。

路径清单集中在 `main/executive.ks`；boot 只保留 `0:/main/executive.ks` 这一个
锚点。模块多起来后，把其余路径常量放 `lib/paths.ks`，不要在 `guidance/`、
`predict/` 里散落 `0:/...` 字面量。

## 预测接口

`main`/`guidance` 不直接调用任何 addon。统一通过 `predict/interface.ks` 返回
lexicon：

```text
ok, source, sampleTime, age, valid,
impactGeo, impactPos, impactTime, miss, reason
```

消费方只认 `ok AND valid`，并检查 `age` 与 `source` 是否适合当前阶段。预测源
（Trajectories / 积分器 / 解析解）可以替换，接口不变。

> kOS 1.5.1 的 `kOS.dll` 内置 `kOS.AddOns.TrajectoriesAddon`（`ADDONS:TR`），
> 旧 BORG 也验证过 `AVAILABLE` / `HASIMPACT` / `IMPACTPOS`。先在终端确认；
> 通过后无动力气动段用 `predict/trajectories.ks`，`integrator.ks` 作为兜底/升级。
> Trajectories 只对活动飞船有效且不建模推力：点火/分级/模式切换后必须使预测失效。
> 详细规则见 `docs/PREDICTION.md`。

## 再入控制

`guidance/reentry.ks` 在预测-校正之外提供闭环姿态控制（SEP 襟翼 + 反作用轮）：
预测器给出 targetAoA/targetBank，控制环换算成 Euler pitch/roll/heading 后
`LOCK STEERING`。当前 AoA < 80° 时 roll/yaw 锁 0。控制参数、hold 测试、
handover 释放规则和 Ctrl+C 应急见 `docs/CONTROL.md`。旧直接
`SHIP:CONTROL` + PIDLOOP 版本归档在 `archive/pid_control_2026-12-01/`，
暂缓开发。`rnt_run` 默认在 600 m AGL 释放襟翼并返回 `handoverClean`；
也可用 `handoverSpeed`/`handoverAGLMin` 在更高处交接，`handoverKeepControl`
让控制不释放。**不自动启动 landing.ks**；landing 的 flap 写入会被仍启用的
`SEPFlapTarget` 覆盖，必须等 release 完成。衔接段见
`guidance/transition.ks`，它复用已锁定的控制并在 AGL<35 km 释放。

## 外部 addon（GameData/kOS-Addons/）

kOS 脚本不能直接调用 mod 的 C# API，需要 kOS addon 程序集。当前依赖：

| addon | 位置 | 用途 |
|---|---|---|
| kOS-Ferram | `GameData/kOS-Addons/Ferram/kOS-AddOns-Ferram.dll` | `ADDONS:FAR`：Cl/Cd/参考面积/动压/Mach/AoA/AoS/气动力/`AEROFORCEAT` |

- 源码/编译工程在 `GameData/kOS-Ferram/Source/`（不在 `Ships/Script` 里），
  安装、重编译步骤见 `GameData/kOS-Addons/Ferram/README.md`。
- 没有这个 DLL 时，`predict/far_aero.ks` 的 `ok=FALSE`；再入预测器/制导
  不工作，但不会凭空伪造气动数据。
- kOS 1.5.1 对外部程序集的 AssemblyWalk 有漏扫风险；安装后先用
  `tools/tests/far_probe.ks` 确认 `ADDONS:HASADDON("FAR")` 和
  `ADDONS:FAR:AVAILABLE`。

## 不要添加

- `config/`：参数归 boot。
- `assets/`、`src/`、`build/`：kOS 不使用；`.ksm` 只放 `archive/`。
- 按阶段分的顶层目录（`boostback/`、`landing/` 等）：统一放 `guidance/`。
- 多 MB 的 JSON/预设表：volume 0 的加载/列表会变慢；优先用小 `.ks` lexicon。

## 运行时路径

- `0:/boot/...`：kOS 会把 archive 的 boot 脚本复制到飞船硬盘；改的是本目录
  `Ships/Script/boot/` 这份。
- `0:/logs/...`：所有 `LOG ... TO` 的目标目录；目录已存在，文件由 `LOG` 创建/追加。
- `0:/data/...`：只读数据；需要写回时先写临时文件再替换，避免半截文件。
- `0:/archive/...`：编译产物/旧版本；不参与飞行加载。
