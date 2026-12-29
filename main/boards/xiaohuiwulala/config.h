#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>
#include <driver/spi_common.h>
#include <driver/uart.h>
#include <sdkconfig.h>

/*
 * 产品分支外设差异（Git 分支同名）：
 * - 打印机：UART0=打印机；有 PCA9557；GPIO2=打印机 CTS
 * - 智能体：UART0 暂空；有 PCA9557
 * - 小慧音箱：扩展芯片 FCA9555Q（地址 0x20）；UART0=ML307R；
 *   补光灯=GPIO1 PWM（高电平点亮）；灯键=FCA9555 P13；
 *   充电=TP4056，P10=CHRG 低为充电中，P14=STDBY 低为充满；
 *   GPIO9=语音芯片唤醒（极性见 PULSE_WAKE_ACTIVE_HIGH）；GPIO14=扩展芯片中断
 */
#define BOARD_PRODUCT_NAME       "小慧音箱"
/* 1=启用 FCA9555（音量键 / 灯键 / 指示灯 / 电池锁存 / 充电状态 / 摄像头与功放电源） */
#define ENABLE_PCA9557           1
#define ENABLE_BOARD_PRINTER     0
/* 1=GPIO3 ADC 测电池电量。0 时不采样、不打印，不上报电量、不按电量关机，充电检测保留 */
#define ENABLE_BATTERY_ADC       1
#define ENABLE_LED_BUTTON        1

#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 16000

// 麦克风1=ES7210 MIC1，麦克风2=ES7210 MIC2，喇叭回采=ES7210 MIC3（ES8311 ES_OUTP/OUTN）。
// TDM 四槽，DMA 保留前三槽，AFE 格式 MMR。MIC4 原理图悬空。
#define AUDIO_INPUT_REFERENCE    true
#define AUDIO_AEC_PLAYBACK_REFERENCE 0
/* MIC3 线电平回采的基准增益。音量低于 90 时会再往上补，音量拉满时保持这个值。 */
#define AUDIO_AEC_REF_GAIN_DB    0
/* 两只咪头中心距，实测 CN7/CN8 约 1cm。 */
#define AUDIO_DOA_MIC_SPACING_M  0.01f

#define AUDIO_I2S_GPIO_MCLK GPIO_NUM_41
#define AUDIO_I2S_GPIO_WS   GPIO_NUM_39
#define AUDIO_I2S_GPIO_BCLK GPIO_NUM_40
#define AUDIO_I2S_GPIO_DIN  GPIO_NUM_42
#define AUDIO_I2S_GPIO_DOUT GPIO_NUM_38

// Audio I2C 总线（GPIO12=SCL, GPIO13=SDA），有 PCA9557 时与其共用
#define AUDIO_CODEC_I2C_SDA_PIN  GPIO_NUM_13
#define AUDIO_CODEC_I2C_SCL_PIN  GPIO_NUM_12
#define BOARD_I2C_PORT           I2C_NUM_1
#define AUDIO_CODEC_ES8311_ADDR  ES8311_CODEC_DEFAULT_ADDR
/** ES7210 7-bit I2C 地址（已核对固定 0x41，禁止再扫描 0x40/0x42/0x43） */
#define AUDIO_CODEC_ES7210_ADDR  0x41

// 按键定义
// BOOT_BUTTON_GPIO: GPIO0 物理按键（配网/对话）
// VOLUME_UP/DOWN、灯键都在 FCA9555 上，不占用 ESP32 GPIO。
#define BUILTIN_LED_GPIO        GPIO_NUM_48
#define BOOT_BUTTON_GPIO        GPIO_NUM_0
/**
 * GPIO1 是补光灯 PWM。GPIO3 只做电池 ADC。
 * GPIO14 是 FCA9555 的 INT#。GPIO43 留给 UART0 TX（ML307R）。
 */
#define BATTERY_ADC_GPIO        GPIO_NUM_3
#define LED_BUTTON_GPIO         GPIO_NUM_NC
#define EXT_IO_INT_GPIO         GPIO_NUM_14
#define VOLUME_UP_BUTTON_GPIO   GPIO_NUM_NC
#define VOLUME_DOWN_BUTTON_GPIO GPIO_NUM_NC

// FCA9555Q（I2C 地址 0x20，A2/A1/A0=GND，SCL=12, SDA=13）
// P00 音量+  P01 音量-  P02 指示灯  P04 耳机检测  P05 功放使能（仅出声前拉高）  P07 电源键（按下为低）
// P10 充电中  P11 屏复位  P12 摄像头电源（待机低，打开前拉高）  P13 灯键
// P14 充满  P15 电池锁存  P16 4G 复位  P17 4G 开机
#define PCA9557_I2C_ADDR         0x20

#define DISPLAY_WIDTH   320
#define DISPLAY_HEIGHT  240
#define DISPLAY_MIRROR_X true
#define DISPLAY_MIRROR_Y false
#define DISPLAY_SWAP_XY true

#define DISPLAY_OFFSET_X  0
#define DISPLAY_OFFSET_Y  0

// ST7789 SPI 时钟（GPIO47=MOSI, GPIO48=SCLK）；40MHz 稳定，可试 60/80MHz
#define DISPLAY_SPI_CLOCK_HZ  (80 * 1000 * 1000)

#define DISPLAY_BACKLIGHT_PIN GPIO_NUM_45
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT false  //当 output_invert = true 时，LEDC 的 PWM 逻辑会反相：

/* Camera enable switch.
 * 诊断用：置 0 可完全跳过摄像头初始化，用于确认“开对话即复位”是否由摄像头引起。
 * 正常使用置 1。摄像头通过 sccb-ng 复用板级 I2C 总线，不再自建/销毁 I2C。 */
#define ENABLE_CAMERA 1

/* Camera pins */
#define CAMERA_PIN_PWDN -1
#define CAMERA_PIN_RESET -1
#define CAMERA_PIN_XCLK 8
// Camera SCCB shares the board I2C bus with audio codec/PCA9557.
// 摄像头 SCCB 走板级 I2C。GPIO1 是补光灯 PWM，禁止 fallback 占用。
#define CAMERA_PIN_SIOD AUDIO_CODEC_I2C_SDA_PIN
#define CAMERA_PIN_SIOC AUDIO_CODEC_I2C_SCL_PIN
#define CAMERA_FALLBACK_PIN_SIOD GPIO_NUM_NC
#define CAMERA_FALLBACK_PIN_SIOC GPIO_NUM_NC

#define CAMERA_PIN_D7 46
#define CAMERA_PIN_D6 18
#define CAMERA_PIN_D5 17
#define CAMERA_PIN_D4 15
#define CAMERA_PIN_D3 6
#define CAMERA_PIN_D2 4
#define CAMERA_PIN_D1 5
#define CAMERA_PIN_D0 7
#define CAMERA_PIN_VSYNC 11
#define CAMERA_PIN_HREF 10
#define CAMERA_PIN_PCLK 16

#define XCLK_FREQ_HZ 20000000

/* TF card over SPI (CAM_VSYNC/I2C pins muxed). Set 0 to disable board TF usage.
 * When off, GPIO2 is used as UART0 CTS (do not mount TF at the same time). */
#define ENABLE_TF_CARD         1
#define TF_CARD_SPI_HOST       SPI2_HOST
#define TF_CARD_SPI_MOSI_PIN   GPIO_NUM_11
#define TF_CARD_SPI_SCLK_PIN   GPIO_NUM_12
#define TF_CARD_SPI_MISO_PIN   GPIO_NUM_13
#define TF_CARD_SPI_CS_PIN     GPIO_NUM_2
#define TF_CARD_MOUNT_POINT    "/sdcard"
#define TF_CARD_MAX_FILES      5
// Boot test must not wipe the card. exFAT still fails to mount until formatted to FAT32.
#define TF_CARD_FORMAT_IF_FAIL 0
// Shared/long traces on the muxed I2C pins are marginal at 10MHz; 4MHz is safer.
#define TF_CARD_SPI_FREQ_KHZ   4000

// 灯光控制。GPIO1 经 NPN 低边开关驱动补光灯，高电平点亮，用 PWM 调亮度。
#if ENABLE_PCA9557
#define LIGHT_CONTROL_GPIO      GPIO_NUM_1
#else
#define LIGHT_CONTROL_GPIO      GPIO_NUM_2
#endif
#define CHARGING_PIN            GPIO_NUM_NC  /* 充电走 FCA9555 P10/P14，GPIO9 做语音唤醒 */
/* 电池电压：GPIO3 / ADC1_CH2 */
#define ENABLE_PULSE_WAKE        1
#define PULSE_WAKE_GPIO          GPIO_NUM_9
/*
 * IO9 唤醒极性：一个宏切换两种接法，运行期 GPIO 中断唤醒（xiaohuiwulala.cc）
 * 与待机轻睡眠唤醒源（Deepsleep.c）同时生效，不用改两处。
 *   0 = 拉低唤醒：低电平有效，内部上拉，下降沿中断。
 *       低脉冲是串口位，不要求保持 PULSE_WAKE_MIN_HIGH_MS。
 *   1 = 高电平唤醒：高电平有效，内部下拉，上升沿中断。外部高电平必须
 *       连续保持 >= PULSE_WAKE_MIN_HIGH_MS，短于这个时间的毛刺不开麦。
 */
#define PULSE_WAKE_ACTIVE_HIGH   1

/* 由上面的宏派生的实际参数，两处唤醒代码统一引用，避免各写各的写岔。 */
#if PULSE_WAKE_ACTIVE_HIGH
#define PULSE_WAKE_ACTIVE_LEVEL   1
#define PULSE_WAKE_WAKEUP_INTR    GPIO_INTR_HIGH_LEVEL   /* 轻睡眠电平唤醒 */
#define PULSE_WAKE_EDGE_INTR      GPIO_INTR_POSEDGE      /* 运行期边沿中断 */
#define PULSE_WAKE_PULL_UP_EN     GPIO_PULLUP_DISABLE
#define PULSE_WAKE_PULL_DOWN_EN   GPIO_PULLDOWN_ENABLE
#define PULSE_WAKE_EDGE_STR       "rising"
#else
#define PULSE_WAKE_ACTIVE_LEVEL   0
#define PULSE_WAKE_WAKEUP_INTR    GPIO_INTR_LOW_LEVEL
#define PULSE_WAKE_EDGE_INTR      GPIO_INTR_NEGEDGE
#define PULSE_WAKE_PULL_UP_EN     GPIO_PULLUP_ENABLE
#define PULSE_WAKE_PULL_DOWN_EN   GPIO_PULLDOWN_DISABLE
#define PULSE_WAKE_EDGE_STR       "falling"
#endif

/* 高电平唤醒时，有效电平要连续保持这么久才算一次。低脉冲唤醒不使用。 */
#define PULSE_WAKE_MIN_HIGH_MS   30

/* 一次判定结束后再屏蔽这么久才重新打开中断，避免边沿风暴。 */
#define PULSE_WAKE_REENABLE_MS   30

/* UART0：仅 ENABLE_BOARD_PRINTER=1 时初始化为外挂打印机。
 * 921600 8N1 + 硬件流控：GPIO2 = CTS（听打印机忙信号，ESP 输入）。
 * 说明：打印机侧常标成 RTS/BUSY，接到主机必须是 CTS；若配成 RTS 会变成 ESP 输出顶总线。
 * 小慧音箱：UART0=ML307R（GPIO43/44，暂用 115200）；补光灯=GPIO1 PWM。
 * 日志/烧录走 USB Serial/JTAG。 */
#define BOARD_UART0_NUM          UART_NUM_0
#define BOARD_UART0_TX_PIN       GPIO_NUM_43
#define BOARD_UART0_RX_PIN       GPIO_NUM_44
#define BOARD_UART0_CTS_PIN      GPIO_NUM_2
#define BOARD_UART0_RTS_PIN      UART_PIN_NO_CHANGE
#define BOARD_UART0_BAUD         115200
#define BOARD_UART0_RX_FLOW_THRESH 122
#define BOARD_UART0_RX_BUF_SIZE  4096
#define BOARD_UART0_TX_BUF_SIZE  8192
#define BOARD_UART0_TX_CHUNK     512

/* 打印流 HTTP：云端主动拉流开启；局域网推送默认关闭。ML307R 占用 UART0 时须保持 ENABLE_BOARD_PRINTER=0。
 * 云端拉流：先整包落到 PSRAM，再转发 UART0（不占内部 SRAM）。 */
#define ENABLE_PRINTER_HTTP_SERVER  0
#define PRINTER_HTTP_PORT           8080
#define PRINTER_HTTP_MAX_BODY       (256 * 1024)       /* 局域网推送整包上限 */
#define PRINTER_HTTP_MAX_JOB        (4 * 1024 * 1024)  /* 云端拉流整任务上限（PSRAM） */
#define PRINTER_HTTP_TOKEN          "6S543uYaM68jtfGDBF2z"
#if ENABLE_BOARD_PRINTER
#define ENABLE_PRINTER_HTTP_CLIENT  1
#else
#define ENABLE_PRINTER_HTTP_CLIENT  0
#endif
/* 打印任务队列：多入口入队，单 worker 串行 GET→UART；可条件预取下一单 */
#define PRINTER_JOB_QUEUE_DEPTH           8
#define PRINTER_PREFETCH_ENABLE           1
#define PRINTER_PREFETCH_PSRAM_RESERVE    (512 * 1024)
/* 打印结果回传：POST {base}/api/print/client/{mac}/tasks/{id}/result */
// #define PRINTER_MCP_API_BASE        "http://mcp.xueai.com.cn"
#define PRINTER_MCP_API_BASE        "http://39.105.34.43:3005"
/* POST /tasks/{id}/result 的 result_status */
#define PRINTER_RESULT_NOT_PRINTED  0  /* 未打印（未取到数据/队列取消等） */
#define PRINTER_RESULT_SUCCESS      1  /* 打印成功 */
#define PRINTER_RESULT_FAILED       2  /* 打印失败（已开始发送但失败/中止） */
/* AI 出图等待：屏幕「图片正在生成中...」；设备每 2s 拉任务列表；等待中不语音 */
#define PRINTER_IMAGE_WAIT_TIMEOUT_MS   600000  /* 10 分钟 */
#define PRINTER_IMAGE_WAIT_POLL_MS      2000
/* 首轮列表 GET 推迟：STT 触发 wait 时 TTS 尚未开始，立刻 TCP 会抢网导致「相/相关」卡顿复读 */
#define PRINTER_IMAGE_WAIT_FIRST_POLL_DELAY_MS  12000
/* TTS 停稳后再拉列表 */
#define PRINTER_IMAGE_WAIT_QUIET_MS     800
/* 列表 GET 失败时退避，避免反复 TCP 超时抢占 WiFi/TTS */
#define PRINTER_IMAGE_WAIT_FAIL_BACKOFF_MAX_MS  30000
#define PRINTER_MCP_TASKS_PATH_FMT      "%s/api/print/client/%s/tasks"
#define PRINTER_IMAGE_WAIT_LIST_MAX     (64 * 1024)
/* 上一单空闲后的额外间隔（毫秒）；给走纸/寻标收尾，避免第二单被吃掉 */
#define PRINTER_JOB_GAP_MS          2500
/* 一单打完后等待 CTS 空闲（低电平=可发送）再开下一单；超时最长时间 */
#define PRINTER_CTS_WAIT_MS         120000
/* 下一单前等状态空闲（非 printing，且有纸）的最长时间 */
#define PRINTER_NEXT_JOB_READY_MS   60000
/* 单帧 UART 发送等待 TX done / CTS 的超时 */
#define PRINTER_UART_TX_TIMEOUT_MS  30000
/* A4 协议：结束定位 ACK 后轮询 10 04 05 等待「A4打印完成」的最长时间 */
#define PRINTER_A4_STATUS_POLL_MS       120000
#define PRINTER_A4_STATUS_POLL_INTERVAL_MS  200
/* 说明书单页 A4 完成条件为 A4打完+缺纸；连续卷纸请保持 0，只等 bit6 */
#define PRINTER_A4_DONE_REQUIRE_NO_PAPER  0
/* 下一单前要求有纸（no_paper=0）；卷纸/A4 连续打建议 1 */
#define PRINTER_NEXT_JOB_REQUIRE_PAPER   1
/* 多单换纸：上一单成功后语音提示，等用户确认再发下一单 */
#define PRINTER_PAPER_CONFIRM_ENABLE     1
/* 等待换纸确认总超时（超时则剩余队列按未打印清空） */
#define PRINTER_PAPER_CONFIRM_TIMEOUT_MS 300000
/* 超时前每隔多久重新语音提示一次 */
#define PRINTER_PAPER_CONFIRM_REPROMPT_MS 60000
/* 开始/结束定位帧 ACK 超时 */
#define PRINTER_A4_CTRL_ACK_MS      2000
/* 联网后试验入队固定 URL（1=启用，验证完请改回 0） */
#define ENABLE_PRINTER_HTTP_TEST_PULL  0
#define PRINTER_HTTP_TEST_PULL_URL "http://39.105.34.43:3005/api/print/public/eafc27bb-ba01-4199-b33f-9cf17180b35b/stream"
    // "http://mcp.xueai.com.cn/api/print/public/eafc27bb-ba01-4199-b33f-9cf17180b35b/stream"

// ML307C：GPIO43 TX / GPIO44 RX。出厂是自适应波特率，自适应最高只到 115200，手册也建议固定 115200。
#ifdef CONFIG_XIAOHUI_ENABLE_ML307_4G
#define ENABLE_ML307_4G          1
#else
#define ENABLE_ML307_4G          0
#endif
/* 语音键按住这么久 = 4G/WiFi 模式互切，重启生效（没配过网则重启进配网） */
#define WIFI_MODE_SWITCH_HOLD_MS 5000
#define ENABLE_AUTO_NETWORK_SWITCH 0
#define ML307_TX_PIN             BOARD_UART0_TX_PIN
#define ML307_RX_PIN             BOARD_UART0_RX_PIN
#define ML307_DTR_PIN            GPIO_NUM_NC
/* 复位和开机在 FCA9555 上：P16=nRST，P17=PWR_EN。高电平经三极管把模块脚拉低。
 * ESP32 没有直连的 RESET 脚。P16 不能长期为高，否则模块一直复位。
 * P17 拉高是按下开机键：约 0.5–1s 开机，超过约 2.5s 会关机，所以只能打短脉冲。
 * 命令发出后先静默这么久再拆串口、重新初始化。马上拆串口等于把复位掐断，
 * 信号差时软复位就没有断电上电的效果。 */
#define ML307_RESET_PIN          GPIO_NUM_NC
#define ML307_RESET_ACTIVE_LOW   1
#define ML307_RESET_HOLD_MS      200
/* ML307C 的 PWR_ON/OFF：关机时拉低 2s~3.5s 开机，开机时拉低 3.5s~4s 才关机。
 * P17 拉高经三极管把该脚拉低。开机用短脉冲，整机关机用长脉冲让模块自己下电。 */
#define ML307_PWRKEY_PULSE_MS    2500
#define ML307_PWRKEY_OFF_MS      3800
#define ML307_REBOOT_WAIT_MS     2000
/* 只有 CSQ 0–10 才算确认信号不好。11 及以上不再软重启模块。
 * CSQ 99 是未知，超时和 AT 失败也不是。
 * 连续 3 次、间隔 5 秒，并且模块重启后仍如此，才允许离开 4G。 */
#define ML307_POOR_CSQ_MAX       10
#define ML307_CSQ_POLL_MS        5000
#define ML307_POOR_CSQ_STREAK    3
/* 满格仍是 CSQ 25–31。满格却连不上服务器时软重启一次，冷却期内不连着重启。 */
#define ML307_FULL_CSQ_MIN               25
#define ML307_SERVER_REBOOT_COOLDOWN_MS  60000
/* AtUart 使用 UART0，引脚映射到 GPIO43/44 */
#define ML307_UART_PORT          UART_NUM_0
#define ML307_CONNECT_BAUD       115200
#define ML307_RUNTIME_BAUD       115200
#define ML307_BAUD               ML307_RUNTIME_BAUD
/* 松开开机键后再等 +MATREADY。ML307C 在这之前发 AT 或 CFUN 会失败。 */
#define ML307_BOOT_DELAY_MS      8000
#define ML307_DETECT_WAIT_MS     30000
#define ML307_DETECT_RETRIES     3
#define ML307_NETWORK_TIMEOUT_MS 90000
/* 4G 模式没拿到 PDP 时一直后台重试。超时不切 WiFi，只有确认信号连不上才离开。 */
#define ML307_BOOT_RETRY_INTERVAL_MS 30000
/* LBS: AT+MLBSLOC 先回 OK，坐标在之后的 +MLBSLOC URC 里。 */
#define ML307_LBS_COMMAND_TIMEOUT_MS  5000
#define ML307_LBS_URC_TIMEOUT_MS      20000
/* 没拿到坐标就等这么久再查一次，124 限流和 126 都走同一个间隔。 */
#define ML307_LBS_FAIL_BACKOFF_MS     30000
/* 连续失败时重试间隔逐次翻倍到这里为止；限流(124)时一直 30s 重试只会把模组拖着不睡。 */
#define ML307_LBS_FAIL_BACKOFF_MAX_MS (10 * 60 * 1000)
/* 定位成功后的刷新间隔，避免设备移动后一直上报开机时的那个点。 */
#define ML307_LBS_REFRESH_INTERVAL_MS (10 * 60 * 1000)
/* 精度差又离上次位置超过这个距离的结果先拒，连续拒这么多次后接受（设备真搬走了）。 */
#define ML307_LBS_MAX_JUMP_KM         300
#define ML307_LBS_JUMP_ACCURACY_M     5000
#define ML307_LBS_MAX_JUMP_REJECTS    2
/* 超过这个精度的结果认为是运营商兜底的粗定位（省会/归属地），不采用。 */
#define ML307_LBS_MAX_ACCURACY_M      20000
/* 缓存位置最多上报多久，过期后宁可不报位置也不报一个错的。 */
#define ML307_LBS_CACHE_MAX_AGE_S     (24 * 60 * 60)

#endif // _BOARD_CONFIG_H_
