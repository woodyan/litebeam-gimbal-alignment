# LiteBeam 无线网桥自动对准

把无线网桥装在双轴云台上，让笔记本根据网桥信号自动搜索水平和俯仰方向，寻找并保持一个信号较强的位置。项目面向户外移动架设，现场可以使用移动电源和笔记本，提前准备好软件后无需互联网运行。

远距离定向无线链路对天线朝向敏感。搬动设备后，人工反复观察信号并调节方向比较耗时。本项目将双向信号读数与舵机位置结合，先做大角度搜索，再在候选区域内精调。两端计划用于公里级点对点通信，实际距离和链路性能仍需户外验证。

![LiteBeam 安装在双轴舵机云台上](docs/images/gimbal.jpg)

*移动端网桥安装在双轴云台上，底部固定在三脚架。*

## 设备清单

| 设备 | 数量 | 作用 |
| --- | --- | --- |
| Ubiquiti airMAX LiteBeam 5AC 无线网桥 | 2 台 | 一台固定为对端，一台装在云台上作为移动端。历史调试记录为 LiteBeam 5AC，Gen2 对应型号 LBE-5AC-Gen2，请以设备铭牌核实具体版本 |
| 飞特 ST-3215-C018 总线舵机 | 2 个 | 组成水平和俯仰两轴，历史测试分别使用 ID 1 和 ID 2 |
| 飞特舵机调试板／USB 转串口接口 | 1 套 | 笔记本通过 USB 与总线舵机通信，FD 调试软件用于初始设置 |
| 双轴云台支架、网桥连接件、三脚架 | 1 套 | 固定舵机和网桥，提供水平与俯仰转动 |
| 移动电源 | 按需 | 为移动端提供 12 V 舵机供电和 24 V 网桥供电，对端也需要独立供电 |
| 24 V 无源 PoE 注入模块、网线 | 至少 1 套 | 将电源和以太网连接到网桥，笔记本接模块的 LAN 口 |
| Windows 笔记本 | 1 台 | 运行 Python 程序，通过有线网络读取移动端信号，并通过串口控制云台 |

## 移动供电和接线

本项目使用具有 12 V 和 24 V 输出的移动电源。12 V 路为舵机系统供电，24 V 路通过无源 PoE 注入模块为无线网桥供电，方便在无市电的户外移动架设。电源实际输出、接头极性和舵机供电方式以手头设备标识为准。

![移动电源的 12V 和 24V 接口](docs/images/power.jpg)

*移动电源接口标有 12V OUT 和 24V IN/OUT，连接前核对接口的实际输出。*

![LiteBeam 和直流供电的 PoE 注入模块](docs/images/poe.jpg)

*PoE 模块的 DC 接口接供电，PoE 口接网桥，LAN 口接笔记本。*

```text
固定端                                        移动端
固定端供电 → LiteBeam Station  )) 无线链路 ((  LiteBeam AP ← 安装在双轴云台
                                                  │ 网线
移动电源 24 V → PoE 模块 DC                    PoE 口
                         PoE 模块 LAN ← 网线 → 笔记本
移动电源 12 V → 舵机供电系统 → 水平舵机 ID 1 / 俯仰舵机 ID 2
笔记本 USB → 飞特调试板／串口接口 → 舵机通信总线
```

现场测试中，云台端配置为 AP PtP，固定端配置为 Station PtP。两端预先配置相同的无线网络和密码，设置各自不冲突的管理 IP。AP 选择工作信道，Station 关联后跟随。笔记本有线连接移动端，能访问移动端管理页面并不代表两端已经无线关联。

LiteBeam 5AC Gen2 官方规格为 24 V 无源 PoE，供电线对为 4、5 正极和 7、8 回路。图中的模块也标有相同线对。使用其他型号或 PoE 模块前，核对网桥铭牌、模块输出电压、极性及线序，避免将带电 PoE 口接入不兼容设备。[Ubiquiti 官方规格](https://techspecs.ui.com/uisp/wireless/litebeam-5ac?subcategory=all-wireless)

## 搜索流程

1. 笔记本通过有线网络读取移动端 airOS 状态，通过串口读取两轴实际位置。
2. 保持当前俯仰，水平从一端扫到另一端，记录各位置的双向 RSSI，比较信号较强的区域。
3. 在候选区域做水平和俯仰十字采样与拟合，并检查侧翼信号与回位后的读数。
4. 云台停在选定位置，日志保存位置和信号数据。首遍没有有效双向信号时反向再扫一遍，仍无有效信号则报告并尝试回到起点。

两遍水平搜索没有信号时，可以调整俯仰或检查对端状态后重试。反射和环境变化可能形成局部峰值，室内找到的峰值需要在实际户外链路复核。本项目尚未完成 3 km 以上户外链路验证。

## 安装与首次配置

在 Windows 笔记本安装 Python 3.10 或更新版本及 USB 串口驱动。联网时在项目目录安装依赖，出发前准备好 Python、驱动和依赖，现场即可离线运行。

```powershell
python -m pip install -r requirements.txt
```

舵机 SDK 已包含在 `vendor/`，其许可证位于 `vendor/LICENSE.ftservo`。完成机械安装后确认线缆余量及全行程，检查硬件限位、舵机 ID 和使能状态，退出占用串口的 FD 软件。电源、供电板与舵机连接依照实际板卡标识。

笔记本有线网卡配置与移动端同网段且不冲突的地址。以下地址和端口仅为本次项目示例，按现场设备替换。

```powershell
# 只读两轴状态，默认串口 COM4
python .\bridge_alignment.py status

# 查看移动端证书指纹，并通过可信方式核对
python .\bridge_alignment.py --ap 192.168.1.103 --source 192.168.1.66 fingerprint

# 替换为已核对的 SHA-256 指纹，按提示输入 airOS 账号和密码
python .\bridge_alignment.py --ap 192.168.1.103 --source 192.168.1.66 --fingerprint VERIFIED_SHA256 save-web-login

# 已关联时读取双向信号，MAC 替换为实际 Station 无线 MAC
python .\bridge_alignment.py --ap 192.168.1.103 --source 192.168.1.66 --station-mac STATION_MAC --web sample
```

## 户外运行

将固定端和移动端架设、供电，笔记本连接移动端 PoE 模块的 LAN 口和舵机调试板。确认两端已完成无线配对设置，移动端保持可通过有线访问。

```powershell
# 显示计划，不驱动云台
python .\bridge_coarse_cross.py --source 192.168.1.66 --station-mac STATION_MAC

# 开始水平粗扫与二维精调，会驱动云台
python .\bridge_coarse_cross.py --source 192.168.1.66 --station-mac STATION_MAC --execute
```

如端口或移动端 IP 不同，添加 `--port COM5` 或 `--ap 实际IP`。搜索时在设备旁观察，确认限位、支架和线缆允许完整行程。日志位于 `logs/alignment/`。实际搜索时间随转动距离、设备反馈和无线关联状态变化。

## 认证与凭据

首次保存登录信息时，程序验证 airOS 登录，并使用 Windows 当前用户的 DPAPI 加密保存账号、密码和证书指纹至 `%LOCALAPPDATA%/LiteBeamAlignment/`。更换 Windows 用户或电脑后需要重新配置。

程序对每次 HTTPS 连接校验证书 SHA-256 指纹，再向 `/api/auth` 提交登录信息。服务端返回的 cookie 和 `X-CSRF-ID` 保存在运行进程内，读取 `/status.cgi` 时随请求发送。首次获取的指纹应通过可信方式核对。

## 测试与许可证

```powershell
python -m unittest test_bridge_pan_coarse test_gimbal_safety
```

项目使用 MIT 许可证。飞特 SDK 版权和许可证保留在 `vendor/LICENSE.ftservo`。
