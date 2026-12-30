# 92测试

**小慧 ESP32-S3 · 2.3.18**

AI 开口前可播放最长 480 毫秒的本地提示音，回复语音就绪后提示音提前淡出。AI 说完后，续聊静默等待从 10 秒延长到 15 秒。首次唤醒的静默计时仍为 10 秒。

本分支用于日常开发与联调。生产设备请使用 [production 分支的 R5 固件](https://github.com/chenlikun2010/xiaohuiesp32/tree/production)。

[下载全量固件](firmware/xiaohui-2.3.18-test92-full.bin) · [更新说明与校验值](UPDATE_NOTES.md)

适用 ESP32-S3、16 MB Flash。全量镜像从 `0x0` 写入，会重置配网信息。烧录前请确认设备型号、环境及备份。

| 配置 | 当前值 |
| --- | --- |
| 分支 | `main` |
| OTA | `http://8.138.213.92:8002/xiaozhi/ota/` |
| 用户服务 | `http://8.138.213.92` |
