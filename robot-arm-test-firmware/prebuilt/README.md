# 九电机 MIT 速度测试固件

适用 DM-MC-02（STM32H723VGTx），源码版本 [9b55655](https://github.com/Guo-beep112241/can-bus-bench/tree/9b55655/robot-arm-test-firmware)。
使用 Rust 1.100.0 和锁定依赖构建 release，构建时将用户目录映射到 /build，ELF 已移除调试信息。
此文件对应固定版本，后续源码更新不会自动更新它。尚未在实机上验证此构建。

下载 ELF 和 SHA256SUMS 后，在所在目录核对 SHA-256。
Windows PowerShell 可用 `Get-FileHash .\arm-mit-speed-v1-9b55655.elf -Algorithm SHA256`。
确认目标板及 SWD 调试器后执行以下命令。

```sh
probe-rs download --chip STM32H723VGTx --verify arm-mit-speed-v1-9b55655.elf
probe-rs reset --chip STM32H723VGTx
```

通过妙板 USB 串口发送 `STATUS`，应返回 `# arm MIT speed v1`。只查看反馈时不要按 START。

**START 会自动使能并转动电机。** 仅用于外壳已固定、轴周围无障碍的空载测试，需准备物理断电措施。
先核对[接线、电机参数及测试流程](../README.md)。每轮结束后全体零速 2 秒。
