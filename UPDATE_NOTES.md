# 小慧固件更新说明 · 生产版 2.3.14 R5

## 2.3.14 R5 · 2026-12-22

生产版本以 [53c4dda](https://github.com/chenlikun2010/xiaohuiesp32/commit/53c4dda590b0cc2f7376dbefe06cb38e0de27e6d) 为基线。镜像内部版本号仍为 `2.3.14`，请用下方校验值区分 R5。

- 播放本地“在的”时暂停向云端发送麦克风音频，播完清空这段预录，避免设备把应答音当作指令。
- 保留“小慧小慧”双呼和 GPIO9 外部唤醒。请在应答结束后再说指令，与应答重叠的语音会被丢弃。
- 沿用生产服务地址和原有聆听时长。测试分支的 15 秒续聊与新提示音未合入本版。

## 全量固件

[xiaohui-2.3.14-r5-prod-full.bin](firmware/xiaohui-2.3.14-r5-prod-full.bin) · 16,312,839 字节 · 写入地址 `0x0`

| 对象 | SHA-256 |
| --- | --- |
| 全量镜像 | `00d83b46115e799d3992692c9a60180370a1fea2a8286407c2b6d3a71c92bd76` |
| 应用镜像 | `72a42aa0ca2d38e313b4d48c779dc0acd7fac2fe174c4a0988756c401c8190ce` |
| 应用 ELF | `59c5d00a9ba9ce71d373ca505652989e8dd9e59be80b6e9c387da8fa03062e0f` |

## 2026-12-30 · 分支整理

保留已发布的原始镜像。构建所需的 ML307、Wi-Fi、摄像头和音频驱动定制源码位于 `components/`。其余依赖由 ESP-IDF 组件管理器按 `dependencies.lock` 获取。简体中文语言头文件已包含在 `main/assets/lang_config.h` 中。

使用 ESP-IDF 6.1.0，在本分支根目录运行 `idf.py build`。首次构建需能获取依赖或具备对应的组件缓存。默认目标为 ESP32-S3，生成的全量镜像位于 `build/merged-binary.bin`。重新构建会产生新的构建标识，上表校验值仅对应本分支附带的原包。
