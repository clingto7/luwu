# 机器狗 SSH 连接

## 连接

在 workspace 根目录运行：

```sh
./scripts/connect_robotdog.sh
```

它会使用 `robotdog.ssh.conf` 中的 `robotdog` 别名（用户 `luwu`、端口 `22`、当前热点 IP `172.20.10.3`）。首次连接时检查并确认 SSH 主机指纹；确认后输入树莓派上 `luwu` 账户的密码。密码不保存在仓库中。

手机热点可能重新分配 IP。若连接失败，先在树莓派屏幕确认当前 IP，然后更新 `robotdog.ssh.conf` 的 `HostName`。

## 配置公钥免密登录

在本机、网络可达机器狗时运行：

```sh
./scripts/setup_robotdog_ssh_key.sh
```

脚本在本机 `~/.ssh/id_ed25519` 生成密钥（首次运行会询问密钥口令；若该密钥已存在则复用），并通过 SSH 将公钥追加到树莓派的 `~/.ssh/authorized_keys`。安装公钥时仍需用现有账号认证一次。此后运行连接脚本即可使用公钥登录；如密钥设有口令，SSH 可能会询问该口令。

## SSH 调试

```sh
nc -vz -w 3 172.20.10.3 22
ssh -vvv -F robotdog.ssh.conf robotdog
```

`nc` 只检查 TCP 端口连通性；`ssh -vvv` 显示 SSH 协议握手和认证进度。排障日志不要包含密码、私钥或其他凭据。
