# 双臂协作：Agent 指定动作，驱动核实接触

先核对本轮授权和[观测](perception.md)。使用另一臂避让不等于交接。操作臂、先后、夹姿、交接位置、进退路线和分段均由 Agent 决定，不套固定位置、左右顺序或段数。遵守指定分工、部位和传递方式，不能擅自将空中交接改成桌面中转。

## 从当前状态开始

- 依据最新 `look` 和 `grip_state`，不要从头重放。`holding` 表示双指有夹持证据，`contact` 仅接触，`empty` 未检测到负载，`unknown` 不确定。开度、接触和单张照片都不能证明物品身份。上段实动失败时先[停止](recovery.md)，不可借分段重试。
- 只写当前能安全完成的[动作](trajectory.md)。若后续取决于物体姿态、夹爪接触或通道是否露出，选可稳定保持且有退路的段末。中段 `rua.segment(actions)`，可只动一臂。每段[预检、选案、执行一次](compare.md)；成功后新 `look`，重测当前夹持面和通道再选下一段。持物不用主动近拍，不复用旧帧或旧像素。
- 保持负载可显式加 `dict(type="assert_grasp", arm=holder)`。已夹稳的臂不补 `close`。同一段内不抓第二件物品。

## 同物交接的安全条件（不是动作模板）

- 接收臂闭爪用 `dict(type="gripper", arm=receiver, action="close", receive_from=donor)`。交出臂可从上段一直持物；本段无需包含拾取，另臂不动。不按交出臂开度预设接手宽度。预检 `runtime_checks` 的 `transfer` 不是夹稳证明。
- 共同夹持期间不可拖动。交出臂松开用 `dict(type="gripper", arm=donor, action="open", release_to=receiver)`；可与接手同段，也可另段。跨段时先核对上段 `transfers[].same_load=true` 和新图 `grip_state.same_load=true`，预检应含 `release_to`。驱动在松开前复核同物；单侧接触、失夹或同物不确定就停，不用普通 `open` 绕过。
- 接手后由 Agent 决定如何撤离、搬运与收尾。放置时确认落点有可见支撑，最终释放不填 `release_to`。若任务要求桌面中转，放稳、退开并新拍后是一次独立拾取，不用空中接手参数。逐臂核实 `home_verified`，保持、退开或脱离接触都不代表归位。
