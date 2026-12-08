# LiteBeam 云台对准

Windows 本地工具，通过 airOS 状态和飞特串口云台进行方向搜索。现场运动前确认两轴安装行程与硬件限位一致。室内反射可能形成局部峰值，长距离链路需要现场验证。

安装 Python 3.10 或更新版本，联网执行 python -m pip install -r requirements.txt。飞特 SDK 位于 vendor，保留其 MIT 许可证。离线使用前准备 Python、串口驱动和依赖。

先执行 python bridge_alignment.py status 查看云台。通过可信连接核对 python bridge_alignment.py fingerprint 显示的证书指纹，再执行 python bridge_alignment.py --fingerprint VERIFIED_SHA256 save-web-login，输入用户名和密码。使用 python bridge_alignment.py --web sample 检查链路。使用 python bridge_coarse_cross.py --source WIRED_IP --station-mac STATION_MAC --execute 进行水平粗扫和二维精调。IP、MAC、端口与行程应按现场配置。两遍无法获得双向遥测则停止搜索。俯仰未对准时应调整俯仰并重新搜索。--execute 会驱动云台。

认证流程中，bridge_login.py 使用 Windows 当前用户的 DPAPI 加密账号、密码与证书指纹，保存于 LOCALAPPDATA/LiteBeamAlignment。bridge_web.py 每次 TLS 连接检查证书 SHA-256 指纹，先 GET 首页，再 POST /api/auth，取得会话 cookie 和 X-CSRF-ID，随后请求 /status.cgi 时附带两者。会话值保存在进程内。首次获得的指纹需要通过可信渠道核对。

运行 python -m unittest test_bridge_pan_coarse test_gimbal_safety 检查现有测试。当前项目仍属实验性，现场条件需要自行验证。
