# 离轨制导设计（LEO → Reentry）

**状态：M1 基础探针、M1.5 entry corridor 测试已实现；M2a 固定近地点
entry-pass 扫描已加入，尚未飞行验证；最终 TIG/Δv 求解待下一步。**

M2a/M2b：

- `predict/deorbit.ks`：固定目标近地点，在未来 TIG 上扫描 entry 点；
- 扫描时用天体固连目标经纬度与 Earth 自转后的 entry 经度比较；
- M2b 加入 entry uprange 目标；从 pad3 沿 incoming ground-track 的反方向构造
  entry target。Flight16 entry→landing 量级约5764 km，当前实测最佳 entry 点到
  pad3 约4999 km，因此 v2 扫描参数先改为 `entryUprange=5000 km`；
- M2b 改为二维扫描：TIG（24 h、600 s 步长）× 目标近地点列表
  `[80,85,89,95,100,110,120,130] km`；
- 当前输出一个最接近 entry target 的候选 TIG、目标近地点、Δv、entry 点和
  距离；
- 仍不执行点火，不做法向修正，未做最终 entry 目标精调。

v60 的 `reentry.ks` 在 `preEntryAlignAGL=150 km` 到 `entryStartAGL=100 km`
之间保持机头指向速度正向（地面相对速度），到 100 km 才初始化 entry 预测/
控制。用户要求 entry 改回100 km、150 km 只做正向姿态预对齐。

M1.5 入口走廊测试（`RCP_MODE="corridor"`）：

- 只允许 `pe>150 km` 且 `ecc<=0.05` 的 LEO；
- 只使用 `raptor1`；
- 点火前关闭所有其他引擎；
- 使用 raptor1 的实际推力轴构造姿态目标（`lts_engine_info` /
  `lts_target_steering`），对齐 `-SHIP:VELOCITY:ORBIT`，默认误差2°、超时20 s；
- 点火期间更新逆速度姿态目标，并持续检查其他引擎；发现异常引擎亮起立即中止；
- 若 `deorbitTestPerigee>0`（默认 89000 m），以当前状态反算 retrograde Δv，
  使点火后近地点达到该高度；否则回退到 `deorbitTestDv`；
- 89 km 对应 Flight16 的近地点半径6460 km（KSP Earth 半径约6371 km），
  而不是报告平均球口径的81.9 km；
- 执行纯 retrograde 点火并记录实际近地点；
- 目标 perigee 存在时使用闭环 cutoff：每 0.05 s 读取
  `SHIP:ORBIT:PERIAPSIS`，当前近地点达到目标值时关闭油门；
- 目标 perigee 关闭时的累计 Δv 只作为日志/超时保护，不再作为停止条件；
- 在 AGL 150 km 由 reentry 先保持速度正向姿态，到 AGL 100 km 才进入 entry 预测/控制；
- 不搜索目标 pass，不接 lowalt/landing；
- 用于判断现有 reentry 是否能接受最小 Δv 路径的浅 FPA。

这只是入口走廊测试，不是最终离轨制导。

M1 当前产物：

- `predict/orbit.ks`：二体轨道读取、RK4 传播、远/近地点检查、150 km interface 穿越；
- `tools/tests/dop.ks`：读取当前轨道和 pad3，打印倾角可达性与不同
  `dv` 的 entry FPA；
- 探针只读状态并做无动力传播，不点火、不锁油门；
- 当前探针只回答“纯 retrograde 到 150 km 的 FPA/速度”，还没有做多圈 pass 搜索。

本文定义从当前 LEO 轨道选择回收窗口、执行离轨点火，并在再入界面接入
`guidance/reentry.ks` 的方案。实现代码和测试后续按本文推进。

## 1. 任务边界

离轨段负责：

```text
当前 LEO 轨道
  → 读取轨道
  → 选择回收窗口和离轨点
  → raptor1 点火
  → cutoff
  → 滑行到 entry interface
  → 释放控制
  → 交给 guidance/reentry.ks
```

不负责：

- 重新设计发射轨道；
- 轨道平面变更；
- boostback、entry burn；
- landing 段和塔架机械捕获；
- 根据人工输入指定 LEO 高度、倾角或轨道相位。

## 2. 已确认约束

| 项目 | 决定 |
|---|---|
| LEO 轨道来源 | 程序读取当前 `SHIP:ORBIT` 和 `SHIP:BODY`，不手工输入高度/倾角 |
| 回收目标 | pad3，pad 回收 |
| 再入界面 | **AGL 150 km** |
| 离轨方式 | 纯 retrograde，不允许法向/平面变更 |
| 离轨发动机 | 仅 `raptor1` |
| 优化目标 | 能够完成回收即可；不要求最小 Δv；优先近地点/入口走廊与目标可回收性 |
| 轨道倾角 | 不改；目标纬度不可达时 No-Go |
| 轨道选择范围 | 当前 LEO 轨道的未来若干圈中选最佳回收 pass |
| 完成条件 | 到达 150 km entry interface 并交给 reentry |

### 目标纬度可达性

纯 retrograde 不改变轨道平面。若 pad3 纬度超出当前轨道倾角可达范围：

```text
|padLatitude| > inclination + tolerance
```

则直接返回 No-Go，不做平面变更。程序读取到的实际倾角决定可达性，不使用
预设发射场或预设倾角。

### 150 km 预对齐与 100 km entry 启动

v60 起保持：

```text
preEntryAlignAGL = 150000 m   # reentry 开始姿态预对齐
entryStartAGL    = 100000 m   # entry 预测/控制才开始
```

150 km 到 100 km 之间由 `reentry` 的 pre-entry 阶段保持机头指向速度正向
（地面相对速度），不启用 FAR entry 预测、不部署 entry 舵面；到 100 km
才初始化 entry 控制。

150 km 处 FAR 气动数据可能不可用或处于极低动压，`predict/far_aero.ks`
的 v53 NaN 保护仍然必须保留；离轨段不得依赖 FAR 做轨道传播。

## 3. 关键风险：再入 FPA 可能不同

现有 RCP entry 日志在 AGL≈100 km 时大约为：

```text
V/S ≈ -795 m/s
Mach ≈ 25
```

这对应较陡的再入 FPA。LEO 纯 retrograde 离轨到 150 km 后，通常会更浅，
可能接近“跳跃再入”一侧。

因此 M1 必须先做再入窗口验证：

1. 从当前 LEO 轨道做一次纯 retrograde 离轨，但不执行实际点火；
2. 传播到 150 km，得到 FPA、速度和相对 pad3 的位置；
3. 用现有 entry 预测器/`rnt_run` 做无点火或短时测试；
4. 判断现有 reentry 是否需要修改参数；
5. 如果当前 reentry 只能接受更陡的 FPA，需重新讨论：
   - 修改 reentry 的 entry corridor；
   - 或允许更陡的离轨（会增加 Δv，与最小 Δv 目标冲突）。

在 M1 之前不把“当前 entry 必然能处理 LEO 浅再入”作为假设。

## 3.1 Flight16 离轨参考（2026-12-28 研究）

研究文件：

```text
../研究/Flight16_TransonicGuidance/starship_flight16_post_deorbit_analysis.md
```

核心拟合结果：

```text
离轨 Δv                 ≈49.1 m/s（显示速度差 -48.5 m/s）
离轨后 a                 ≈6538.24 km
离轨后 e                 ≈0.01196
离轨后 i                 ≈30.495°
离轨后周期               ≈87.69 min
近地点半径               ≈6460.03 km
近地点高度（平均球）     ≈81.9 km
近地点高度（WGS84）      ≈87.0 km
```

关键是需要转换到 KSP/RSS Earth 的高度基准。KSP 本地 Earth 半径约为
6371.01 km，因此 Flight16 的近地点半径对应：

```text
6460.03 - 6371.01 ≈ 89.02 km   （KSP 高度）
```

所以在本项目的 kOS 里应把 Flight16 参考目标理解为 **约89 km 的
`ORBIT:PERIAPSIS` 高度**，而不是直接把报告中的 81.9 km 输入 KSP。

Flight16 的 FPA 非常浅：

```text
燃烧结束        ≈ -0.16°（约241 km）
100 km          ≈ -0.52°（地面相对）
官方 entry 82.84≈ -0.29°（地面相对）
最负            ≈ -0.72°（约160.7 km）
```

这说明浅 FPA 是星舰正常再入形态，不应为了追求“更陡”而把近地点压到
-50 km。项目当前 60 m/s 离轨后的近地点约109 km，确实高于 Flight16
的弹道近地点；当前轨道高度约313 km，比 Flight16 离轨前的约230 km
更高，因此不能直接照搬 Flight16 的49 m/s：

```text
当前313 km轨道：
目标近地点 89 km  → 约66 m/s
目标近地点 82 km  → 约68 m/s
```

Δv 敏感度：±1 m/s 切向误差约造成近地点 ±3.3 km。后续 cutoff 必须
使用预测/实际近地点/FPA闭环，不能仅靠固定点火时间。

## 3.2 M1 实测基线（2026-12-28）

`tools/tests/dop.ks` 在 LEO 上得到：

```text
body=Earth
alt=312943.3 m
ap=314444.7 m
pe=312032.8 m
period=5438.6 s
inc=0.006°
```

目标：

```text
pad3 lat=28.5321°
maxLat=0.006°
reachableByInclination=0
```

结论：**当前轨道与 pad3 不兼容**。纯 retrograde 不改变轨道平面，因此以当前
倾角无法到达 pad3；按已确认的“不允许平面变更”约束，这一状态必须返回 No-Go。
当前问题不是离轨求解器，而是 LEO 轨道平面不在 pad3 的纬度带上。

### 第二次运行（日志追加）

随后在同一 `deorbit.log` 追加了一次非 LEO 状态：

```text
alt=309498.2 m
ap=313023.9 m
pe=-1381951.3 m      # 近拱点已在地球内部
period=4437.6 s
inc=72.807°
ecc=0.145204
reachableByInclination=1
```

这条轨道倾角已经可以覆盖 pad3，但偏心率 0.145、近拱点远低于地面，
飞船实际已经在一条高能再入轨道上，不是可用于选择离轨窗口的稳定 LEO。
所以：

- `wait=600/1200` 的统一结果是 `already at or below entry interface`；
- `wait=0, dv=20..250` 得到 FPA≈-5.0°..-6.1°，只是继续把已再入轨道压陡；
- 这组数据不能作为 LEO 最小 Δv 离轨的依据。

`dop.ks` 现在增加 LEO 分类：只有近拱点高于 150 km 且偏心率不高于 0.05
才执行 FPA 扫描；否则打印 `non-LEO; FPA scan skipped`。第二次运行的这一状态
应被归入 No-Go，而不是进入离轨规划。

### 第三次运行（有效 LEO）

随后日志中的第三条轨道：

```text
alt=313025.7 m
ap=326406.7 m
pe=313025.3 m
period=5446.5 s
inc=72.8°
ecc=0.001
orbitClass=LEO
reachableByInclination=1
```

这条是近圆 LEO，倾角可以覆盖 pad3，满足“只允许纯 retrograde”的初始轨道
条件。该轨道上到 150 km interface 的基线：

```text
dv=40 m/s  : 近拱点高于150 km，无解
dv=60 m/s  : FPA=-0.586°, speed=7858.1 m/s, t=2006.3 s
dv=80 m/s  : FPA=-1.083°, speed=7838.6 m/s, t=1564.5 s
dv=120 m/s : FPA=-1.689°, speed=7799.6 m/s, t=1193.7 s
dv=160 m/s : FPA=-2.135°, speed=7760.6 m/s, t=1006.4 s
dv=200 m/s : FPA=-2.508°, speed=7721.7 m/s, t=887.5 s
dv=250 m/s : FPA=-2.914°, speed=7672.9 m/s, t=785.8 s
```

`wait=600/1200 s` 的 FPA 变化约在 0.02°–0.06° 内，说明在这条近圆轨道上
等待时间对入口状态影响很小，真正需要求解的是目标经度/下落点 pass。

下一步可以在这条轨道上做 M2 的候选 pass 搜索；但最小 Δv 路径仍然落在
FPA≈-0.6° 附近，现有 reentry 的入口 corridor 仍需验证。第二次非 LEO 的
FPA 数据（约 -5°..-6°）不用于 LEO 规划。

要验证 pad3 回收，需要先进入：

```text
近圆 LEO（ecc≈0，近拱点高于150 km）
倾角 >= 28.53°
```

同一轨道上到 AGL 150 km 的离轨基线：

```text
dv=40 m/s  : 近拱点仍高于150 km，无法到达 interface
dv=60 m/s  : FPA=-0.705°, speed=7854.5 m/s, t=1877.7 s
dv=80 m/s  : FPA=-1.152°, speed=7835.0 m/s, t=1505.6 s
dv=120 m/s : FPA=-1.735°, speed=7796.0 m/s, t=1166.3 s
dv=160 m/s : FPA=-2.171°, speed=7757.1 m/s, t=989.2 s
dv=200 m/s : FPA=-2.539°, speed=7718.0 m/s, t=875.3 s
dv=250 m/s : FPA=-2.941°, speed=7669.3 m/s, t=777.0 s
```

等待时间 0/600/1200 s 对 FPA 影响很小。由 `dv=40` 无解、`dv=60` 可进入可知，
到 150 km 的最小 Δv 约在 40–60 m/s 之间（粗略约 47 m/s）；这条最小 Δv
路径的 FPA 约在 -0.2° 到 -0.7° 量级，比现有 entry 日志在 AGL≈100 km 的
`V/S≈-795 m/s` 浅得多。即使先解决轨道倾角，现有 reentry 的入口 corridor
仍需另行验证和调整。

## 4. 总体算法

### 4.1 读取当前状态

程序直接读取：

```text
SHIP:ORBIT:INCLINATION
SHIP:ORBIT:PERIOD
SHIP:ORBIT:APOAPSIS
SHIP:ORBIT:PERIAPSIS
SHIP:ORBIT:LAN
SHIP:ORBIT:ARGUMENTOFPERIAPSIS
SHIP:ORBIT:TRUEANOMALY
SHIP:ORBIT:ECCENTRICITY
```

以及实时状态：

```text
r = -SHIP:BODY:POSITION
v = SHIP:VELOCITY:ORBIT
body radius
body mu
body rotation
```

目标从 pad3 的 waypoint 读取，使用与 RCP/landing 相同的 targetContext：

```text
targetContext["geo"]
targetContext["altitude"]
targetContext["name"]
```

### 4.2 轨道传播

M1 先用二体 Kepler/RK 传播：

```text
r' = v
v' = -mu * r / |r|^3
```

只用于高空离轨和滑行；不调用 FAR，不使用当前 reentry 的 AoA 气动积分器。

传播目标：到达 `entryInterfaceAGL=150000 m` 时的状态：

```text
rE, vE
entryGeo (lat/lng)
entryFPA
entrySpeed
timeToEntry
```

地球自转必须计入目标经度和 entry 点计算。J2、太阳/月球摄动先不加入；如果
对比 KSP 轨道和测试飞行误差超过门槛，再在 `predict/` 中增加修正项。

### 4.3 候选回收 pass

搜索当前 LEO 轨道未来若干圈的下降段：

```text
for revolution in 0 .. maxSearchRevs:
    for descending pass:
        if target latitude not reachable:
            reject
        generate burn candidate
```

候选数量、扫描步长由参数控制；先扫描足够宽的窗口，再做局部加密。候选
不使用固定发射场或固定高度假设。

### 4.4 离轨点求解

纯 retrograde 模式下有两个基本未知量：

```text
t_burn   点火中心时刻/轨道位置
dv       沿 -v 方向的离轨 Δv
```

先求理想脉冲：

```text
v_burn_after = v_burn_before - unit(v_burn_before) * dv
```

传播到 `entryInterfaceAGL=150 km`，得到 entryGeo、FPA、速度和
timeToEntry。

约束：

```text
entry AGL = 150 km
entry 点接近目标 entry 点
entry FPA 位于可行窗口
dv <= dvBudget
```

求解方法：

1. 每个 pass 采用一维扫描找初始解；
2. 用二分/Newton 修正 t_burn 和 dv；
3. 先用纯 retrograde；不增加法向 Δv；
4. 如果纯 retrograde 无法同时满足位置和 FPA，优先报告 No-Go，不偷偷加入平面变更。

### 4.5 目标 entry 点

pad3 是最终 landing 目标；离轨段需要瞄准的是 **150 km 处的 entry interface 点**，
它通常应在 pad3 的 uprange 方向偏移，而不是直接位于 pad3 正上方。

实现时引入：

```text
entryUprange
```

用来定义 entry 点相对 pad3 的偏移。该值由 M1 的再入走廊和现有 entry 试飞
校准，不能仅凭离线假设固定。最终仍传给 reentry 的 targetContext 是 pad3，
由 reentry 在进入大气后完成剩余修正。

### 4.6 评分

对所有可行解：

```text
主目标：能够完成回收（entry corridor + 目标 + landing）
次目标：等待时间最短
次目标：entry 点横向误差最小
次目标：FPA/速度裕度最大
```

硬约束优先于评分：如果 dv 最小但 entry FPA 超出窗口，该解不可用。

## 5. 离轨点火执行

### 5.1 发动机

只使用 tag 为 `raptor1` 的发动机。实现时需要：

```text
找到 raptor1
确认它在当前 stage/状态可用
读取实际推力
```

不启动 raptor2/raptor3。其他引擎必须保持关闭；不能让 landing 或 RCP 的
“全部引擎”逻辑混入离轨段。

单发 Raptor1 的推力有限，点火时间可能较长。因此必须使用有限点火模型，不能
把瞬时脉冲求出的 Δv 直接当成短点火时间。

### 5.2 有限点火修正

1. 先按瞬时脉冲求 `t_burn` 和 `dv`；
2. 由质量、raptor1 实际推力和当前加速度估算点火时长；
3. 把点火中心前移半个点火时长；
4. 执行过程中持续传播当前状态；
5. 用实际预测的 entry interface 误差决定 cutoff；
6. cutoff 后立即释放油门和姿态控制。

### 5.3 姿态

离轨点火使用纯 retrograde 方向：

```text
burn direction = -normalize(v)
```

姿态误差、推力轴、实际推力和点火时间都必须记录。不允许在离轨段调用 landing
的翻转或 pre-ignition 逻辑。

## 6. 与 reentry 的交接

交接契约：

```text
dor_run(params, targetContext) -> summary
summary:
    ok
    reason
    tig
    dvPlanned
    dvActual
    burnStart
    burnEnd
    entryGeo
    entryAGL
    entryFPA
    entrySpeed
    entryTime
    handoffTarget
```

交接前必须：

1. 油门归零；
2. 释放 deorbit 的 steering 锁；
3. 关闭或恢复 raptor1 的专用控制；
4. 确认 `targetContext` 仍指向 pad3；
5. 记录预测 entry interface 状态；
6. 再把控制交给 reentry。

reentry 负责从 150 km entry interface 到 highalt、lowalt、landing 的后续阶段。
离轨段不能在 entry 开始后继续写舵面或油门。

## 7. 建议文件划分

| 文件 | 职责 | 状态 |
|---|---|---|
| `docs/DEORBIT.md` | 本文档 | 新建 |
| `predict/orbit.ks` | 当前轨道读取、二体 RK4、perigee 检查、150 km interface 穿越 | M1 已实现，待飞行验证 |
| `predict/deorbit.ks` | entry target / TIG × 近地点二维扫描（M2b） | 已实现，待飞行验证 |
| `guidance/deorbit.ks` | 离轨规划和 raptor1 点火执行 | 待实现 |
| `tools/tests/dop.ks` | 只读轨道/FPA 探针 | M1 已实现，待飞行验证 |
| `tools/tests/rcp.ks` | 新增 `corridor` 模式（M1.5） | 固定 Δv 点火 + 150 km 接通 entry/highalt |
| `tools/tests/leo.ks` | LEO → 离轨 → reentry 测试入口 | 待实现 |
| `lib/site.ks` 或类似模块 | 把 RCP 的目标解析抽成共用接口 | 待定 |

M1 探针运行：

```kos
RUNPATH("0:/tools/tests/dop.ks").
```

它会写 `logs/deorbit.log`，不改变姿态、油门和轨道。

### 目标解析的现状

`rcp_resolve_target()` 目前在 `tools/tests/rcp.ks` 内。离轨制导不能依赖
`tools/`，因此实现阶段应把 waypoint/geo/altitude 解析移到可复用的 `lib/`
模块，RCP 和新离轨测试入口共同使用。

## 8. 参数草案

下列参数为设计草案，具体值在 M1/M4 根据飞行日志校准：

```text
entryInterfaceAGL              150000 m
deorbitEngineTag               raptor1
deorbitMaxDv                   待定
deorbitMaxSearchRevs           待定
deorbitSearchStep              待定
deorbitBurnThrottle            1.0
deorbitEntryFpaMin             待定
deorbitEntryFpaMax             待定
deorbitEntryUprange            待定
deorbitCutoffError             待定
deorbitBurnTimeout             待定
```

`preEntryAlignAGL=150 km` 是姿态预对齐高度；`entryStartAGL=100 km` 是
entry 预测/控制起点。两者有意不同。

## 9. 日志和失败状态

离轨日志单独写：

```text
logs/rcp.log
```

M1 只读探针使用 `DOP` 前缀；后续离轨制导建议使用 `DOR` 前缀：

```text
DOP probe ...
DOP target ...
DOP wait ...

DOR orbit ...
DOR candidate ...
DOR plan ...
DOR burn ...
DOR cutoff ...
DOR handoff ...
```

失败状态必须明确区分：

```text
no-plan          无法找到满足约束的回收 pass
target-unreachable  目标纬度超出当前倾角
missed-tig       错过点火时刻
engine-missing   raptor1 不存在/不可用
engine-failure   点火失败或中断
dv-budget        Δv/推进剂不足
entry-miss       到达界面但预测误差过大
```

失败时优先留在轨道，不自动进入 reentry；不要在无法确认轨道时执行半程点火。

## 10. 测试计划

### M1：轨道与走廊

- 读取当前 LEO 轨道并打印轨道要素；
- 传播当前轨道到 150 km entry interface；
- 对比 KSP轨道和现有再入日志；
- 对多个候选 pass 生成预测，不点火；
- 测量纯 retrograde 离轨后的 FPA/速度。

### M2：规划器

- 固定目标 pad3；
- 输出 TIG、dv、entryGeo、FPA、timeToEntry；
- 不满足约束时返回 No-Go；
- 对不可达纬度、低推进剂、过时窗口做负测试。

### M3：点火

- 只点燃 raptor1；
- 验证实际推力、姿态、有限点火；
- 关闭发动机并释放控制；
- 检查实际 entry interface 与预测误差。

### M4：全链路

- LEO → 离轨 → 150 km → reentry → highalt → lowalt → landing；
- pad3 pad 模式先验证；
- 再验证 tower 配置（当前 tower 只改变 landing 关机，不在离轨范围）。

### 验收门槛

先不把数值门槛写死，M1 测到基线后确定：

- 实际 entry interface 相对预测的 AGL/位置/FPA 误差；
- 离轨 dv 与计划的误差；
- 是否能稳定进入现有 reentry；
- 最终 pad3 着陆误差；
- 所有失败态都能 No-Go。

## 11. 待实现/待确认

1. M1 需要实测当前 entry 能接受的最小/最大 FPA；
2. `entryUprange` 的基准值需由现有 entry 轨迹校准；
3. raptor1 的单发推力、点火时长和推进剂预算需要测试；
4. v60 已把 `entryStartAGL` 保持100 km，并新增 `preEntryAlignAGL=150 km`；后续验证 pre-entry 正向姿态和 entry 启动高度；
5. RCP 目标解析抽到 `lib/` 的接口命名；
6. 新建 `tools/tests/leo.ks` 后是否保留 RCP 作为独立的 entry/lowalt 测试入口。

## 12. 参考文档

- [CONTROL.md](CONTROL.md)
- [PARAMS.md](PARAMS.md)
- [PREDICTION.md](PREDICTION.md)
- [STRUCTURE.md](STRUCTURE.md)
- [FLIGHTLOG.md](FLIGHTLOG.md)
