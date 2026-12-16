# NanosicKeyboard

English | [中文](README.zh-CN.md)

> [!CAUTION]
> **分发声明：请勿将本项目及其发布文件发布或转载至酷安，严禁使用任何中国的网盘进行分发。**

Nanosic WN8030 POGO magnetic keyboard, 144 Hz precision touchpad, backlight, and tablet-posture bus driver (`NanosicKeyboard.sys` / `NanosicKeyboardHid.sys`) for Xiaomi Pad 6S Pro (`sheng`).

## Features

- QTEE MiAuth device authentication with immediate RPMB release
- Keyboard HID, 144 Hz Precision Touchpad, backlight control, and native Windows tablet-mode (`PNP0C60`) switching

Built as part of [SharkyWoA-sheng](https://github.com/SharkyWoA/SharkyWoA-sheng).

## Touchpad smoothing

The default path sends native 3048 × 2032 coordinates immediately and uses no resampling timer. Optional 288 Hz Hermite smoothing uses 8× logical coordinates and a 7.5 ms interpolation delay.

ShengControlCenter can use the backlight collection (vendor page `0xFF56`, usage `0x01`). Send the two-byte HID feature report `[0x20, 1]` to enable smoothing or `[0x20, 0]` to disable it. Initialize GET with `[0x20, 0]` to read the requested mode. After a change, close the HID handle and reopen it when the replacement child appears.

The driver saves the preference asynchronously in `HKLM\SYSTEM\CurrentControlSet\Services\NanosicKeyboard\Parameters\TouchpadSmooth`. Only a `REG_DWORD` of `1` enables smoothing at startup.

## License

Licensed under the **GNU Affero General Public License v3.0 or later (`AGPL-3.0-or-later`)**. See [LICENSE](LICENSE).
