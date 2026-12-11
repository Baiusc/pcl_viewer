# CS96 Beta 新版 ARM 固件（lidar_mgrd）适配记录

> 实测日期：2026-11-25　设备：`169.254.7.30`（SN `CS96000B01026470003`，CS96-beta，96×800）
> 发布包：`/run/lidar-data/lidar/releases/20261124T074036Z-737ad66a5722`
> 内核：Linux 6.1.83 aarch64

## 1. 结论先说

新版 ARM 包把 `you_see` 交给 **lidar_mgrd**（runsv 守护）管理，上位机的操作方式整体换了。
旧代码里的三处硬编码在新固件上**全部失效**：

| 旧代码假设 | 新固件实际 | 后果 |
|---|---|---|
| `/etc/ys_conf.ini` | 不存在；基准配置在 `/run/lidar-data/lidar/config/ys_conf.ini` | 读配置直接 `CONFIG_INVALID` |
| `/root/you_see` + `pidof you_see` | 程序在 `/run/lidar-data/lidar/releases/*/bin/you_see`，由 mgrd 拉起 | 手工 kill 会与守护进程抢进程，pidof 校验也不可信 |
| 改 INI 的 `work_mode` 再重启 | mgrd 每次拉起 `you_see` 都按自身状态**重写**运行期配置 | 改 INI 的 `work_mode` 无效 |

新固件另有三个可用入口（本次已实机验证）：

| 操作 | 入口 |
|---|---|
| 查状态 | `GET /cgi-bin/lidar_status.cgi` → JSON |
| 切 work_mode | `POST /cgi-bin/lidar_switch.cgi`，body 只允许 `{"work_mode":N}` |
| 重启 | `/usr/libexec/lidar/lidar-service restart`（封装 mgrd），`status` 看 phase |

## 2. 路径与命令（实测）

```text
基准配置        /run/lidar-data/lidar/config/ys_conf.ini      ← 改这里
运行期配置      /run/lidar/manager/ys_conf.ini                ← mgrd 每次拉起 you_see 重新生成
标定            /run/lidar-data/lidar/calibration/ys_calibration.ini
                /etc/ys_calibration.ini 是指向它的软链接（读旧路径仍然可用）
程序            /run/lidar-data/lidar/releases/<ver>/bin/you_see
管理命令        /usr/libexec/lidar/lidar-service {status|restart|...}
模式命令        /run/lidar-data/lidar/current/bin/lidar_mgrctl /run/lidar/control.sock status|switch N
mgrd 描述       /run/lidar/manager.json
持久状态        /run/lidar-data/lidar/state/state.json
```

`lidar-service status` 的真实输出（`run:` 行是 runsv，随后一行是 JSON）：

```json
{"code":200,"message":"状态","model":"CS96-beta","phase":"COMMITTED",
 "confirmed_mode":2,"actual_mode":2,"desired_mode":2,"error":"","pid":1353,
 "initialized":true,"pipeline_verified":true,
 "supported_modes":["histogram","pointcloud","gray","spot"],
 "validated_work_modes":[1,2]}
```

要点：

- **`validated_work_modes` 才是该发布包允许的 work_mode**（本次为 `[1,2]`）。
  `supported_modes` 是平台能力名（还有 histogram/gray/spot），不能直接当 work_mode 用。
- `actual_mode=-1` 表示正在停采/重启，此时不能判成功。
- 切模式返回 `202`（已受理），必须等到 `phase=COMMITTED && actual_mode=N`。

## 3. 模式切换实测

```bash
# 切原始点云
curl -X POST -H 'Content-Type: application/json' \
     -d '{"work_mode":1}' http://<ip>/cgi-bin/lidar_switch.cgi
# -> 202 {"phase":"STOPPING","actual_mode":-1,"desired_mode":1,...}
# 数秒后
curl -s http://<ip>/cgi-bin/lidar_status.cgi
# -> 200 {"phase":"COMMITTED","confirmed_mode":1,"actual_mode":1,"pid":5952,...}
```

- body 多写任何字段都会被拒：`{"code":400,"message":"请求体必须只包含整数 work_mode（0～4）"}`。
- 切换会停采并重启 `you_see`（`pid` 变化），UDP 会中断几秒，随后按新包长继续推流。
- 实测包长：`work_mode=1` → 1561B，`work_mode=2` → 1266B，与解析器常量一致。
- 旧的 `/cgi-bin/switch_point_mode.cgi`、`switch_raw_mode.cgi` 已改为返回 501「此旧入口已停用」。

## 4. 推流目标（center_ip）怎么改才生效

`/run/lidar/manager/ys_conf.ini` 是 mgrd **生成**的，直接改它没用。流程必须是：

```bash
vi /run/lidar-data/lidar/config/ys_conf.ini     # 改 [network] center_ip / center_data_port
/usr/libexec/lidar/lidar-service restart
/usr/libexec/lidar/lidar-service status          # 等到 phase=COMMITTED
grep -E 'center_ip|center_data_port' /run/lidar/manager/ys_conf.ini   # 校验运行期配置
```

实测一个容易误判的现象：

- 连上设备时运行期配置里 `center_ip=169.254.222.6`（本机），但基准配置是出厂值 `192.168.110.15:50027`；
- 只要发生一次 mgrd 重启（切模式也算），运行期配置就**回落到基准配置**，雷达立刻改发往出厂地址。

所以：**判断推流目标是否生效，必须看 `/run/lidar/manager/ys_conf.ini`，不能看基准配置，更不能只看「文件写成功了」。**

## 5. cloud_viewer 的适配方式

`platform/LidarServiceClient` 负责 HTTP 管理接口（跨平台 winsock/POSIX，无 curl 依赖），
`ViewerApp` 按「设备是否暴露 lidar_status.cgi」自动分流：

- 连接时先探测状态：有 JSON 就用 `actual_mode` 初始化当前模式，用
  `validated_work_modes` 生成可选模式位图（新固件没有 `/mnt/mtdblock2/mode`）。
- `Mode` 按钮 / `CV_BETA_SET_MODE`：新固件走 HTTP switch 并轮询到 COMMITTED，**不需要 SSH 密码**；
  旧固件保持「改 INI + 重启 you_see」。
- `Beta Target`：新固件改基准配置 → `lidar-service restart` → 轮询运行期配置校验，
  超时自动回滚原配置并再 restart 一次。
- `Restart you_see`：新固件走 `lidar-service restart` 并用 mgrctl 确认 COMMITTED；
  没配 SSH 密码时退化为「把当前模式再下发一次」，同样能让 mgrd 重拉 you_see。

环境变量 `CV_BETA_HTTP_PORT` 可覆盖设备 HTTP 端口（默认 80，调试用）。

## 6. 控制台中文乱码

MSVC 下源码按 `/utf-8` 编译，但 Windows 控制台默认按本地代码页（GBK）解释输出，
`std::cout` 的中文字面量会显示成乱码。`cloud_viewer_main.cpp` 在 `main` 入口调用
`SetConsoleOutputCP(CP_UTF8)` + `SetConsoleCP(CP_UTF8)`（仅 `_WIN32`）。
重定向到文件/管道时仍是 UTF-8 字节，不改变原有行为。

## 7. 断电重启实测（20261125）：配置不持久化

- **`/run` 是 tmpfs，配置每次开机都重置。** 挂载表里只有 `rootfs`（ramfs）和 `/run`
  （tmpfs），`/mnt/mtdblock2`（jffs2）以 **`boot-copy`** 模式把 flash 内容**单向复制**进
  `/run/lidar-data`（`/etc/lidar/service.conf` 的 `LIDAR_STORAGE_MODE=boot-copy`）。所以只改
  `/run` 下的文件时，`center_ip` / `center_data_port` 只在本次开机有效，**重启后回落镜像默认值**
  （本机实测 `192.168.110.15:50027`）。
- 回写 flash 的正规通道是 `/usr/libexec/lidar/lidar-storage save <kind> <RAM 内绝对路径>`
  （详见 §8）；它内部 `storage_mount rw` → `storage-replace` → `storage_unmount`，写的是 jffs2
  第三分区。`save` 的 kind 是**按文件分的**：`base-config` / `calibration` / `encoder-angle` /
  `network` / `state` / `user-settings` / `fpga-profile`，**用错 kind 会把内容写进另一个文件名下**。
  （因此 `center_ip` 原则上可以用 `save base-config` 持久化，不必每次上电都改；此路径本次未验证，
  见 §9。）
- 结论：**在当前实现下，每次上电后连设备都必须重写一遍 center_ip**，这一步只能靠 SSH；因此
  `betaSshPassword()` 在没有 `CV_BETA_SSH_PASS` / `beta_ssh.conf` 时直接用出厂 `111`，
  不再退化成空值。
- 重启后实测链路：`phase=COMMITTED / mode=2` → 核对目标并
  `CENTER_UPDATED=192.168.110.15:50027-169.254.222.6:50007` → `Radar Live 76800 点`。
- **sshd 比 web 慢**：上电后 80 端口先可用，22 端口十几秒后才 listen，
  期间 `ensureSshReady()` 会轮询，日志区分「已就绪（等待设备启动完成）」和「web 可用但 22 未监听」。
- **`set_ssh.cgi` / `reboot.cgi` 在新固件上已停用**，返回
  `{"code":501,"msg":"此旧入口已停用，请使用配套管理接口。"}` / `501 Not Implemented`。
  网页端「服务配置」页仍在，但后端同样走不通，不要指望 HTTP 拉起 sshd 或重启。
- **sshd 主机密钥每次重启都变**（`ssh-ed25519 SHA256:...` 随机器密钥重生成），
  TOFU 记录会命中 `hostKeyMismatch`，程序自动更新信任并重试一次，日志打 `[HOST-KEY]`。
- **`lidar-service` 反复重启会进 `phase=FAULT`**（`actual_mode=-1`、`pid=0`、
  `error=上次恢复未完成、状态损坏或恢复次数耗尽`）。FAULT 下改配置既不重启 you_see，
  也不会重写运行期配置，`Beta Target` 会报 `TARGET_APPLY_FAILED` 并回滚。
- **FAULT 不需要断电就能恢复**（20261125 实测，修正此前「只能断电」的结论）：恢复次数与故障标志
  记在 tmpfs 的 `/run/lidar-data/lidar/state/state.json` 里，删掉它再 restart 就重新计数、
  重新初始化：

  ```bash
  cp /run/lidar-data/lidar/state/state.json /tmp/state.bak.json   # 先留证据
  rm -f /run/lidar-data/lidar/state/state.json
  /usr/libexec/lidar/lidar-service restart
  /usr/libexec/lidar/lidar-service status      # 等到 phase=COMMITTED
  ```

  实测清文件后 mgrd 会重新走完整初始化（中途仍会打若干次「启动校验或准备失败」，属正常），
  随后 `phase=COMMITTED / pipeline_verified=true`。断电重启同样有效，但没必要。
  第二次实测（标定已回滚成原版）**第 2 次轮询就 COMMITTED**，说明原版标定本身没有启动问题。
- **cloud_viewer 已内置该恢复动作**：`rewriteDeviceFileBySsh` 在写入后检测到 `phase=FAULT`
  会自动「清 `state.json` + restart」并轮询到 COMMITTED；恢复失败才提示用 `.bak` 回滚。
- 169.254 直连链路本身会间歇抖动（实测 80/22 同时掉 2 秒又恢复），HTTP 探测与 SSH 都需要重试：
  连接时的固件探测改为 3 次重试；老路径报 `CONFIG_MISSING` 时会自动改走 mgrd 路径再试一次。

## 8. 标定回写 Flash 实测（20261125）：停采不干净才是 FAULT 的根因

### 8.1 回写通道

```bash
# 先改 RAM 里的文件，再提交进 jffs2
/usr/libexec/lidar/lidar-storage save base-config   /run/lidar-data/lidar/config/ys_conf.ini
/usr/libexec/lidar/lidar-storage save calibration   /run/lidar-data/lidar/calibration/ys_calibration.ini
/usr/libexec/lidar/lidar-storage save encoder-angle /run/lidar-data/lidar/calibration/ys_encoder_angle.csv
```

- 参数只接受 `kind` + **RAM 内的绝对路径**；路径必须是普通文件、非软链接、非空，否则直接返回 1。
- 内部流程：`storage_mount rw`（挂 jffs2 第三分区）→ `storage-replace` 原子替换 →
  `storage_unmount`。全程持 `storage-lock`，与 `lidar-service` 互斥，不会写坏分区。
- 实测三个 kind 均返回 0，写入前后 `md5sum` 一致，事后 `/proc/mounts` 里已无 `mtdblock2`，
  推流不中断。
- 写完要让 `you_see` 重新读标定；`save` 只负责落盘，不负责生效。
- **生效不能用 `lidar-service restart`**（原因见 8.2），要用 `jtag-prepare` / `jtag-resume` 这一对（见 8.3）。

### 8.2 真正的根因：`lidar-service restart` 停采不干净

现象：`save calibration` 成功（md5 `7469e091…`、12872 字节一致），紧接着 `restart` 之后
`phase=FAULT`、`pid=0`、`desired_mode=0`，此后点 `Restart you_see`、切模式、重连一律只回
`上次恢复未完成、状态损坏或恢复次数耗尽`。

关键证据在 mgrd 日志里（`grep -a lidar_mgrd /var/log/messages`）：

```text
WARN  ys_producer_point_cloud_cs96_beta.c:196: [Producer] slot0 错位！预期每面 800 slot，实际 71
ERROR ys_state_machine.c:74: 硬件停采尚未实现：回收应用线程后必须由平台适配器执行 recover
```

那行 ERROR 出现在 **stop 阶段**。`lidar-service restart` 的实现就是：

```sh
restart) "$0" stop ; "$0" start ;;
stop)    : > down ; sv -w 15 stop 服务 ;;
```

`stop` 只让 runsv 停掉 mgrd，**完全没有调用平台适配器的 `quiesce`**，于是：

1. 采集内核模块 `yousee_lidar` 没被 `rmmod`，设备节点仍被占用；
2. FPGA 仍停在上一次的采集状态，没有 `recover`；
3. 下一次 `start` 的启动校验（`工作模式与当前 FPGA 配套不匹配` / `采集设备节点未就绪`）连败，
   状态机把 `desired_mode` 清成 **0**（非法值，合法只有 1/2）；
4. 之后任何 `start` 都拿这个 `desired_mode=0` 去启动 `you_see`，必然再失败 → 死锁在 FAULT。

这也解释了为什么"清了 `state.json` 再 restart 就能好"：清掉后 mgrd 回落到
`/run/lidar/manager.json` 的 `"initial_work_mode":2`，绕开了 `desired_mode=0` 这个坑。

**之前那份"omega_delta 量纲不兼容导致校验失败"的结论是错的**：把 12872 那份标定在健康状态下
写入并重启，第一次轮询就 `COMMITTED`、`pipeline_verified=true`。`-1.3`（7449 早期模板）与
`-0.000570`（12872 实测版）只是两代标定的写法差异，ARM 端照常接受。12872 才是经过实测验证的
真实标定，7449 只是很早的默认参数模板。

### 8.3 正确做法：`jtag-prepare` → 改文件 → `jtag-resume`

厂商在 `lidar-service` 里已经留了"干净停采"的入口，`lidar-platform-beta` 的 `quiesce`
会**停电机 + `rmmod yousee_lidar`**：

```bash
SVC=/usr/libexec/lidar/lidar-service
$SVC jtag-prepare        # stop + platform quiesce（卸载采集模块），写 fpga-jtag=pending
# ... 改 RAM 里的标定，再 lidar-storage save <kind> <RAM 路径> ...
$SVC jtag-resume         # 清 fpga-jtag-state/state.json + start（重新 insmod）
```

实测对照（同一台设备、同一份 12872 标定、连续多轮）：

| 流程 | stderr | 结果 |
|---|---|---|
| `jtag-prepare` | 0 行 | 干净，模块已卸载（`lsmod` 无 yousee） |
| `jtag-resume` | 10 次「启动校验或准备失败」 | `COMMITTED`，`recovery_count=0`（3/3 成功） |
| `lidar-service restart` | — | 第 2 次就 `FAULT`、`desired_mode=0` |

注意：`jtag-resume` 那 10 行 stderr 是**每次启动的固定噪音**（探测 10 次后成功），
不是致命错误 —— 判成功只看 `phase=COMMITTED && pipeline_verified=true`。

完整回写流程：

1. `jtag-prepare`（干净停采；失败就别动设备，并 `jtag-resume` 把服务还回去）；
2. base64 上传 → 覆盖 RAM → 校验字节数；
3. `lidar-storage save calibration|encoder-angle <RAM 路径>`；
4. `jtag-resume`；
5. 轮询 `lidar_status.cgi` 到 `COMMITTED`。

中途任何一步失败都必须执行 `jtag-resume`，否则设备停在停采状态（不推流）。
`jtag-` 前缀是因为它原本给 JTAG 烧写用，但机制正好是「停采 → 改东西 → 重新加载」。

> cloud_viewer 侧对应按钮：`Calib->Flash`（`rewrite_ys_calibration_by_ssh`）与
> `Encoder->Flash`（`rewrite_ys_encoder_angle_by_ssh`），远端脚本已按上面的流程生成
> （`buildPushScript`），并在每个失败分支里带 `jtag-resume` 兜底。

### 8.4 附带修掉的一个坑：重复点按钮把唯一的好备份冲掉

重复点 `Calib->Flash` 时的实际日志：

```text
已备份设备当前版本 -> calib\ys_calibration.ini.bak（12872 字节）
已写入设备并提交 Flash：md5=7469e091…
… phase=FAULT
```

两个问题叠在一起：

1. **设备上躺着的已经是这次要写的那份**（12872 / `7469e091`），所以"备份"备的是它自己，
   写进去的也是同一个内容 —— 白折腾一次 Flash + 停采/恢复；
2. **唯一的那份好备份被覆盖掉了**。若没有手工另存，回滚源就只剩设备里那一份。

根因是备份策略只做了"固定名覆盖"，没有判断"这次写入是否真的有变化"。现在的做法
（`rewriteDeviceFileBySsh`）：

- **内容相同直接跳过**：取回设备当前内容后与待下发逐字节比较，一致就只记一行日志，
  不备份、不写 Flash、不停采（若设备正在 FAULT 则顺手执行一次恢复）；
- **备份前多留一层 `.bak.keep`**：覆盖 `.bak` 之前把上一份另存为 `<名字>.bak.keep`，
  这样即使设备上当时是另一份内容，上一份有效版本仍在。

实测确认回写后的 Flash 内容（只读挂载 `/dev/mtdblock2` 核对）：

```text
-rw------- 12872 ys_calibration.ini     md5=7469e09180fbda2f6a90602aeda5253d
-rw-------  3469 ys_encoder_angle.csv   md5=4b7d74932d27f3883e23d7bf5266115d
```

同一时刻 Flash 里的 `[network] center_ip` 仍是出厂 `192.168.110.15:50027`，
而 RAM 里是 `169.254.7.100` —— 说明**历史上的 center_ip 改动从未走过 `save base-config`**，
§7 那条"每次上电要重写"依然成立。

## 9. 仍未验证 / 下一步

- **心跳**：厂商客户端（`YSCloudScene`）先向雷达 `65000` 发 16B 握手包（含本机 IP、
  command_port、data_port、mode），雷达回 ACK 到 command_port，之后周期性发心跳；
  断开时日志出现 `command_stopped=true`。本次 `cloud_viewer` **只收不发**，实测连续推流
  十几分钟未中断，因此暂未实现握手。若要彻底摆脱 SSH/配置改写（也就摆脱上电后必须改
  center_ip 这一步），需要抓这 16B 包并补齐心跳——这是最有价值的下一个方向。
- **网页终端**：设备 `/www` 带 `web_terminal` 页面（xterm.js），若其 WebSocket 可脚本化，
  可作为 SSH 之外的第二条恢复通道；本次未接入。
- **`save base-config` 能否让 center_ip 真正跨断电持久**：脚本里 `base-config` 分支确实写 jffs2，
  但本次只验证了 `calibration` / `encoder-angle` 两个 kind 的返回值与 md5，没有做「save → 断电 →
  上电核对」的闭环。旁证：只读挂载 flash 看到 `center_ip` 仍是出厂 `192.168.110.15:50027`，
  说明历史改动都没走过这条路。若验证成立，上电后就不必再靠 SSH 重写 `center_ip`。
- **`jtag-prepare` 期间推流中断时长**：实测从 prepare 到 resume 后 COMMITTED 约 8~10 秒
  （含 `rmmod`/`insmod` 与 10 次启动探测），PC 端必须重新 Connect 才能收流。若后续要缩短，
  可考虑只在文件内容确实变化时才停采（目前已按内容相同直接跳过）。
- **`[Producer] slot0 错位！预期每面 800 slot，实际 71`**：mgrd 日志里每次运行都会刷这条 WARN，
  与"原始点云黑竖缝 / slot 0~306 水平角异常"是否同源尚未确认，值得单独查。
