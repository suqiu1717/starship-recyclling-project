# 预测层约定

`main/` 和 `guidance/` 不直接调用任何 addon；所有预测都通过
`predict/interface.ks` 的 lexicon 结果消费。预测源可以替换，接口不变。

## 本机事实

- kOS 1.5.1 的 `kOS.dll` 内置 `kOS.AddOns.TrajectoriesAddon`，即
  `ADDONS:TR`；旧 BORG 已验证 `AVAILABLE` / `HASIMPACT` / `IMPACTPOS`，
  本机 kOS 里还能看到 `TimeTillImpact` / `HasTarget` / `IsVerTwoFour`。
- Trajectories 2.4.5 已安装。使用前仍在终端确认一次 addon 名和后缀，不要凭
  旧安装的记忆写死。
- Trajectories **只对当前活动飞船**有效；只模拟无动力气动段，不建模推力、
  分级、降落伞/襟翼/模式切换。

## 按阶段选预测源

| 阶段 | 预测源 | 用途 |
|---|---|---|
| boostback / entry 点火 | `predict/ballistic.ks` 解析解 | 剩余速度、TGO、点火时长/关机判断 |
| entry 之后 → landing burn 之前（无动力） | `predict/trajectories.ks` | 气动落点、落点误差；TR 不可用时用 `integrator.ks` |
| landing burn / 塔捕末段 | `predict/ballistic.ks` 恒定减速度/二次制导 | 点火高度/时间提示 + 闭环；横向转移单独处理 |
| 高精度/TR 失效 | `predict/integrator.ks`（后续） | 短时域 2D/3D 点质量积分，同一接口 |

**不要把气动预测用于点火段**：TR 忽略推力，会给出错误落点。boostback/entry
的关机判断用解析解；关机后再重新验证 TR 样本。

## 统一结果 lexicon

```text
ok, source, sampleTime, age, valid,
impactGeo, impactPos, impactTime, miss, reason
```

- `source`：`"trajectories"` / `"integrator"` / `"ballistic"` / `"none"`。
- `sampleTime`：采样时的 `TIME:SECONDS`；`age` 由消费方现算。
- `impactTime`：预计落地时间（s）；TR 不提供时用 `-1`。
- `miss`：相对目标点的距离（m）；没有目标时为 `-1`。

## Trajectories 样本有效性

消费方只有在全部满足时才采用：

1. `ADDONS:HASADDON("TR")` 且 `ADDONS:TR:AVAILABLE`。
2. `ADDONS:TR:HASIMPACT` 为真；`IMPACTPOS` 是有限值且天体与
   `SHIP:BODY` 一致。
3. 预测时油门实际为 0、发动机已关闭；自采样后没有分级、发动机模式切换、
   起落架/襟翼/降落伞等构型变化。
4. 姿态与 Trajectories 下降剖面设置一致；FAR/stock 气动模型设置与当前
   飞行一致（FAR 装了就选 FAR）。
5. `age` 不超过约 1.5 s（或两个观测更新周期，取小者）；`TIMETILLIMPACT`
   为正且在配置的地平线内。
6. 连续两个样本的落点漂移小于约 100 m，且 time-to-impact 的减少量与
   `age` 大致相符；落点突然跳变、`HASIMPACT` 变假、任何推力/分级/模式
   事件都立即作废，等一两个更新周期再重新信任。

失败/失效时：气动段用 surface retrograde 保姿态，末段进安全兜底；
boostback/entry 用上一有效值，但禁止基于失效预测关机。

## 解析解（点火段）

`predict/ballistic.ks` 用恒定重力/剩余速度公式：

- boostback：由目标点和当前状态求剩余速度方向/大小、TGO。
- entry：由目标垂直速度求 VGO 和点火时长；关机条件用垂直速度，不用 TR。
- 需要考虑：质量流、Isp、spool、最小节流、重力损失；这些是“规划”而不是
  “落点预测”。

## 末段

恒定减速度剖面 `v_ref = sqrt(v_td^2 + 2*a*h)` 只作为点火/参考速度提示；
实际用高度/垂直速度闭环。横向误差单独用 PD/倾角限制，不要混进垂直油门。
塔捕还需要 go/no-go 门限（横向误差、姿态、速度、结构净空），由
`main/safety.ks` 仲裁。

## 升级路径

1. 先用 TR + 解析解跑通全剖面，记录预测误差。
2. 用飞行日志给 TR 结果做经验修正（风/气动偏差）。
3. 如果末段精度不够：加 10–30 s 短时域 2D/3D 点质量积分，拟合 Cd/Cl，
   与 TR 和飞行数据对比。
4. 仍不够再考虑 3DOF 全程积分或安装 kOS-LTR；都接在
   `predict/interface.ks` 后面，不动 guidance。

不要一上来复制旧项目多 MB 的预设/气动表到 volume 0。

## 终端验证

```kos
IF ADDONS:HASADDON("TR") {
    PRINT ADDONS:TR:AVAILABLE.
    PRINT ADDONS:TR:HASIMPACT.
    IF ADDONS:TR:HASIMPACT {
        PRINT ADDONS:TR:IMPACTPOS.
        PRINT ADDONS:TR:TIMETILLIMPACT.
    }
} ELSE {
    PRINT "TR not installed".
}
```

在无动力下降段和点火后各测一次：点火后应看到 `HASIMPACT` 变假或落点明显
漂移；这正是消费方必须门控的原因。`ADDONS:TR` 只对活动飞船有效——助推器
分离后要把它的 CPU 所在飞船设为活动飞船。
