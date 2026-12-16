# NanosicKeyboard

[English](README.md) | 中文

> [!CAUTION]
> **分发声明：请勿将本项目及其发布文件发布或转载至酷安，严禁使用任何中国的网盘进行分发。**

小米平板 6S Pro（`sheng`）官方 Nanosic WN8030 磁吸键盘、144 Hz 精确式触控板、背光与平板形态总线驱动（`NanosicKeyboard.sys` / `NanosicKeyboardHid.sys`）。

## 主要功能

- QTEE MiAuth 鉴权并在握手后立即释放 RPMB
- 键盘 HID、144 Hz 精确式触控板、背光控制及原生 Windows 平板模式（`PNP0C60`）切换

作为子模块集成于 [SharkyWoA-sheng](https://github.com/SharkyWoA/SharkyWoA-sheng)。

## 触控板平滑

默认模式直接上报 3048 × 2032 原生坐标，不使用重采样定时器。可选的 288 Hz Hermite 平滑模式使用 8 倍逻辑坐标，插值延迟为 7.5 毫秒。

ShengControlCenter 可通过背光控制接口（厂商页 `0xFF56`，用法 `0x01`）发送两字节 HID 特征报告。`[0x20, 1]` 开启平滑，`[0x20, 0]` 关闭平滑。读取时将缓冲区初始化为 `[0x20, 0]`，即可查询请求的模式。切换后请关闭 HID 句柄，待新的子设备出现后重新打开。

驱动会将设置异步保存到 `HKLM\SYSTEM\CurrentControlSet\Services\NanosicKeyboard\Parameters\TouchpadSmooth`。仅当该值为 `REG_DWORD` 类型且等于 `1` 时，驱动才会在启动时开启平滑。

## 许可证

本项目采用 **GNU Affero General Public License v3.0 或更高版本（`AGPL-3.0-or-later`）** 开源，详见 [LICENSE](LICENSE)。
