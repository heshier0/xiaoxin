# 机器人 AP 从 2.4 GHz 升级到 5 GHz 攻略

适用范围：本文是指定机器人 `wlan1`/hostapd 的 5 GHz 改造实测，不是仓库安装脚本的网络默认配置。`packaging/README.md` 明确网络配置由基础镜像提供；在其他机器人上执行前，先核对网卡、国家码、实际 hostapd 配置和恢复通道。

## 1. 目标与实测结果

本文说明如何把机器人 `wlan1` 热点从 2.4 GHz 802.11g 升级为 5 GHz 802.11ac，并提供机器人端硬件检查、安全回滚、配置校验和故障排查方法。客户端部分只说明连接时必须满足的无线与加密要求，不涉及客户端驱动安装或配置过程。

本次升级前后的实测状态如下：

| 项目 | 升级前 | 升级后 |
| --- | --- | --- |
| 频段 | 2.4 GHz | 5 GHz |
| 信道 | 11 | 36 |
| 信道宽度 | 20 MHz，`no HT` | 80 MHz |
| 安全协议 | WPA1/TKIP | WPA2/CCMP |
| 无线模式 | 802.11g | 802.11ac |
| 常见协商速率 | 11～24 Mbps | 81～433 Mbps，随信号动态变化 |
| 热点 SSID | `xiaoxin_ce29` | 保持不变 |

最终机器人端状态：

```text
channel 36 (5180 MHz), width: 80 MHz, center1: 5210 MHz
```

> 注意：协商速率是无线 PHY 速率，不等于文件传输速度。真实 TCP 吞吐还会受半双工、协议开销、信号、干扰、USB 总线和驱动影响。

## 2. 升级前为什么只有约 18 Mbps

机器人原 `/etc/hostapd/hostapd.conf` 的关键配置为：

```ini
hw_mode=g
channel=11
wmm_enabled=0
wpa=1
rsn_pairwise=TKIP
```

这几项会共同把热点限制在旧式 802.11g：

1. 没有启用 `ieee80211n=1`。
2. `wmm_enabled=0`，而 802.11n/ac 高速模式要求启用 WMM。
3. WPA1/TKIP 不允许使用 HT/VHT 高速模式。
4. 2.4 GHz 信道 11 周围存在多个强信号热点，信道竞争明显。

因此 `iw dev wlan1 info` 显示：

```text
width: 20 MHz (no HT)
```

`18 Mbps` 正是 802.11g 的传统 OFDM 速率档位之一，并非无线芯片的硬件上限。

## 3. 升级前必须确认的条件

### 3.1 机器人 AP 网卡必须支持 5 GHz

在机器人上执行：

```bash
iw phy phy0 info
```

至少需要看到：

- `Band 2` 或 5 GHz 信道 36、40、44、48 等；
- `VHT Capabilities`；
- AP 模式；
- 80 MHz 能力。

本机器人 `wlan1` 使用 AIC8800D80，支持 2.4/5 GHz、HT、VHT 和 HE，硬件满足要求。

### 3.2 准备一个兼容的测试终端

首次应用和验收时，需要准备一个满足以下条件的测试终端：

- 支持 5 GHz；
- 支持信道 36；
- 支持 WPA2-Personal/WPA-PSK；
- 支持 AES/CCMP；
- 建议支持 802.11ac 和 80 MHz，以验证升级后的完整性能。

Wi-Fi 6 不代表一定支持 5 GHz，部分 802.11ax 设备只能工作在 2.4 GHz。如果测试终端不支持 5 GHz，修改后将完全看不到机器人热点。

### 3.3 保证有恢复通道

修改热点会断开当前 SSH。优先使用以下任一种方式操作：

1. 机器人有线网口；
2. 机器人本地显示器和键盘；
3. 机器人另一块可访问网卡；
4. 设置自动回滚后再通过热点 SSH 修改。

不要在没有备份和回滚措施时直接 reboot。

## 4. 需要修改的配置项

| 配置项 | 原值 | 新值 | 作用 |
| --- | --- | --- | --- |
| `hw_mode` | `g` | `a` | 从 2.4 GHz 切换到 5 GHz |
| `channel` | `11` | `36` | 使用非 DFS 的 5 GHz 信道 |
| `country_code` | 可能含行尾注释 | `CN` | 设置监管域，值应单独成行 |
| `ieee80211d` | 无 | `1` | 广播国家和信道信息 |
| `wmm_enabled` | `0` | `1` | 启用 HT/VHT 所需的 WMM |
| `ieee80211n` | 无 | `1` | 启用 802.11n |
| `ieee80211ac` | 无 | `1` | 启用 802.11ac |
| `ht_capab` | 无 | HT40/短 GI | 启用 40 MHz HT 能力 |
| `vht_oper_chwidth` | 无 | `1` | 启用 80 MHz VHT |
| `vht_oper_centr_freq_seg0_idx` | 无 | `42` | 信道 36 对应的 80 MHz 中心信道 |
| `wpa` | `1` | `2` | 从 WPA1 改为 WPA2 |
| `rsn_pairwise` | `TKIP` | `CCMP` | 使用 AES/CCMP，允许 HT/VHT |

## 5. 推荐的 hostapd 配置

机器人配置文件：

```text
/etc/hostapd/hostapd.conf
```

推荐内容：

```ini
# 基本接口和驱动
interface=wlan1
driver=nl80211

# Wi-Fi 名称和 5 GHz 无线参数
ssid=xiaoxin_ce29
country_code=CN
ieee80211d=1
hw_mode=a
channel=36
wmm_enabled=1
ieee80211n=1
ieee80211ac=1
ht_capab=[HT40+][SHORT-GI-20][SHORT-GI-40]
vht_oper_chwidth=1
vht_oper_centr_freq_seg0_idx=42

# 安全设置
auth_algs=1
wpa=2
wpa_passphrase=替换为原热点密码
wpa_key_mgmt=WPA-PSK
rsn_pairwise=CCMP
```

必须把 `wpa_passphrase` 替换为原热点密码，不要把示例占位文字直接投入使用。

### 为什么选择信道 36

- 信道 36 是常用的 5 GHz 非 DFS 信道；
- 不需要等待 DFS 雷达检测；
- 对客户端兼容性较好；
- 信道 36 配合中心信道 42，可组成 80 MHz 信道块。

如果现场信道 36 很拥堵，也可以在确认监管域和客户端兼容性后选择 40、44 或 48，但必须同步检查 80 MHz 中心信道配置。

### 当前不要加入 802.11ax 参数

本机器人网卡支持 HE/802.11ax，但当前 hostapd 2.10 的编译版本不支持以下配置项：

```ini
ieee80211ax=1
he_oper_chwidth=1
he_oper_centr_freq_seg0_idx=42
```

加入后会报错：

```text
unknown configuration item
```

因此当前使用 802.11ac 80 MHz。若以后需要开启 Wi-Fi 6 AP，必须先重新编译带 802.11ax 支持的 hostapd，再添加 HE 参数。

## 6. 安全实施步骤

### 6.1 备份原配置

```bash
sudo cp -a /etc/hostapd/hostapd.conf \
  /etc/hostapd/hostapd.conf.pre-5g
```

确认备份存在：

```bash
sudo stat /etc/hostapd/hostapd.conf.pre-5g
```

配置中包含热点密码，建议限制权限：

```bash
sudo chmod 600 /etc/hostapd/hostapd.conf \
  /etc/hostapd/hostapd.conf.pre-5g
```

### 6.2 通过热点 SSH 操作时设置自动回滚

如果当前 SSH 本身就是通过 `wlan1` 热点建立，先设置 3 分钟回滚任务：

```bash
sudo systemd-run \
  --unit=hostapd-ap-rollback \
  --on-active=3m \
  /bin/sh -c 'cp -a /etc/hostapd/hostapd.conf.pre-5g /etc/hostapd/hostapd.conf; systemctl restart hostapd'
```

此回滚任务是临时任务，重启后不会可靠保留。因此第一次应用配置时只重启 hostapd，不要立即 reboot。

### 6.3 编辑配置

```bash
sudoedit /etc/hostapd/hostapd.conf
```

按第 5 节修改，保留原 SSID 和原密码。

### 6.4 做无中断语法检查

hostapd 2.10 没有独立的纯语法检查选项，可使用不存在的接口名让它解析配置后停止：

```bash
sudo install -m 600 /etc/hostapd/hostapd.conf \
  /tmp/hostapd.validate.conf

sudo sed -i \
  's/^interface=.*/interface=wlan-config-check/' \
  /tmp/hostapd.validate.conf

sudo timeout 4 hostapd -dd /tmp/hostapd.validate.conf
```

预期最终因接口不存在而失败，例如：

```text
Could not read interface wlan-config-check flags: No such device
```

这是正常结果。关键是前面不能出现：

```text
unknown configuration item
errors found in configuration file
```

检查结束后删除包含密码的临时文件：

```bash
sudo rm /tmp/hostapd.validate.conf
```

### 6.5 首次应用时只重启 hostapd

```bash
sudo systemctl restart hostapd
```

当前热点 SSH 会立即断开。使用支持 5 GHz 的客户端重新扫描并连接 `xiaoxin_ce29`。

如果 3 分钟内无法重新连接，等待自动回滚任务恢复原 2.4 GHz 配置。

### 6.6 连接成功后取消自动回滚

重新登录机器人后执行：

```bash
sudo systemctl stop hostapd-ap-rollback.timer
sudo systemctl reset-failed hostapd-ap-rollback.service
```

确认当前配置仍为新配置：

```bash
sudo grep -E \
  '^(hw_mode|channel|wmm_enabled|ieee80211n|ieee80211ac|wpa=|rsn_pairwise|vht_oper)' \
  /etc/hostapd/hostapd.conf
```

### 6.7 最后再 reboot 验证持久化

```bash
sudo reboot
```

重启后重新连接热点，并确认：

```bash
systemctl is-active hostapd
iw dev wlan1 info
```

本机器人 `hostapd.service` 可能显示 `disabled`，但会被现有启动依赖拉起。不要只根据 `is-enabled` 判断，应以重启后的 `is-active` 和热点广播结果为准。

## 7. 客户端连接机器人时的兼容要求

客户端的具体系统、驱动和连接命令不属于本文范围。连接机器人热点时必须使用以下参数：

| 项目 | 要求 |
| --- | --- |
| SSID | `xiaoxin_ce29` |
| 频段 | 5 GHz |
| 信道 | 36，5180 MHz |
| 推荐无线能力 | 802.11ac、80 MHz |
| 安全类型 | WPA2-Personal |
| 密钥管理 | WPA-PSK |
| 加密算法 | AES/CCMP |
| 密码 | 与机器人 `wpa_passphrase` 完全一致 |
| 地址获取 | DHCP |
| 机器人地址 | `192.168.42.1` |

客户端不得强制使用以下旧协议：

- WPA1；
- TKIP；
- WEP；
- 仅 2.4 GHz 的无线模式。

WPA1/TKIP 不仅安全性较低，还会阻止 802.11n/ac 使用 HT/VHT 高速模式。若客户端曾保存升级前的 WPA1/TKIP 连接信息，应删除旧网络记录后，按 WPA2-Personal、AES/CCMP 重新建立连接。

## 8. 升级后的验收方法

### 8.1 机器人端检查 AP

```bash
iw dev wlan1 info
```

期望包含：

```text
type AP
channel 36 (5180 MHz), width: 80 MHz, center1: 5210 MHz
```

### 8.2 机器人端检查已接入站点

```bash
iw dev wlan1 station dump
```

关注：

- `signal`；
- `tx bitrate`；
- `rx bitrate`；
- `VHT-MCS`；
- `80MHz`；
- `tx failed`。

本次实测示例：

```text
signal:      -71 dBm
tx bitrate:  81.0 MBit/s VHT-MCS 4 40MHz VHT-NSS 1
rx bitrate: 175.5 MBit/s VHT-MCS 4 80MHz VHT-NSS 1
tx failed:   0
```

### 8.3 测试真实吞吐

机器人启动服务端：

```bash
iperf3 -s
```

外部测试终端执行：

```bash
iperf3 -c 192.168.42.1 -t 20
iperf3 -c 192.168.42.1 -R -t 20
```

第一条测试客户端到机器人，第二条测试机器人到客户端。不要用单次文件复制速度代替双向链路测试。

## 9. 常见故障排查

### 9.1 修改后完全看不到热点

依次检查：

1. 测试终端是否支持 5 GHz 和信道 36；
2. `systemctl status hostapd` 是否运行；
3. `journalctl -u hostapd -b` 是否有未知配置项；
4. 机器人网卡是否支持 5 GHz AP；
5. 配置是否错误加入了当前 hostapd 不支持的 AX/HE 参数。

### 9.2 能看到热点但无法连接

检查：

1. `hostapd.conf` 是否为 `wpa=2`；
2. `wpa_key_mgmt` 是否为 `WPA-PSK`；
3. `rsn_pairwise` 是否为 `CCMP`；
4. 测试终端输入的密码是否与 `wpa_passphrase` 完全一致；
5. 测试终端是否错误缓存了升级前的 WPA1/TKIP 配置；
6. `journalctl -u hostapd -b` 是否记录认证或关联失败。

### 9.3 仍然只有几十 Mbps

检查：

```bash
iw dev wlan1 info
iw dev wlan1 station dump
```

如果 AP 已是 80 MHz，但某一方向只有 40 MHz 或低 MCS，通常与以下因素有关：

- 信号低于约 `-70 dBm`；
- 天线方向或遮挡；
- 同信道干扰；
- USB 2.0 和驱动实现；
- 对端设备省电或无线能力较低；
- 单空间流硬件上限。

不要盲目提高发射功率。无线链路是双向的，只增强 AP 一侧不能改善客户端回传。

### 9.4 国家码仍显示 `00`

部分 AIC 驱动使用 self-managed regulatory domain，可能忽略系统全局监管域。配置中仍应保留干净的：

```ini
country_code=CN
ieee80211d=1
```

优先使用信道 36～48 等非 DFS 信道，不要通过测试参数绕过法规限制。

## 10. 手动回滚到原 2.4 GHz 配置

如果 5 GHz 方案不稳定，通过有线网络或本地终端执行：

```bash
sudo cp -a /etc/hostapd/hostapd.conf.pre-5g \
  /etc/hostapd/hostapd.conf
sudo chmod 600 /etc/hostapd/hostapd.conf
sudo systemctl restart hostapd
```

必要时再执行：

```bash
sudo reboot
```

## 11. 最终检查清单

- [ ] 机器人 AP 网卡支持 5 GHz 和 AP 模式。
- [ ] 已准备支持 5 GHz、信道 36、WPA2/CCMP 的测试终端。
- [ ] 原 hostapd 配置已备份。
- [ ] 通过热点 SSH 修改时已设置自动回滚。
- [ ] `hw_mode=a`、`channel=36`。
- [ ] `wmm_enabled=1`。
- [ ] `ieee80211n=1`、`ieee80211ac=1`。
- [ ] `vht_oper_chwidth=1`、中心信道为 42。
- [ ] `wpa=2`、`rsn_pairwise=CCMP`。
- [ ] 客户端连接类型选择 WPA2-Personal/WPA-PSK 和 AES/CCMP。
- [ ] 未加入当前 hostapd 不支持的 AX/HE 参数。
- [ ] hostapd 语法解析无未知配置项。
- [ ] 首次只重启 hostapd，确认能重新连接后才 reboot。
- [ ] `iw dev wlan1 info` 显示信道 36、80 MHz。
- [ ] 外部测试终端能够连接热点并访问 `192.168.42.1`。
- [ ] 使用 `station dump` 和 `iperf3` 完成双向验收。
