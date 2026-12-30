#ifndef _AT_UART_H_
#define _AT_UART_H_

#include <string>
#include <vector>
#include <functional>
#include <mutex>
#include <list>
#include <cstdlib>
#include <memory>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/event_groups.h>
#include <driver/gpio.h>
#include <driver/uart.h>

// UART事件定义
#define AT_EVENT_DATA_AVAILABLE BIT1
#define AT_EVENT_COMMAND_DONE   BIT2
#define AT_EVENT_COMMAND_ERROR  BIT3
#define AT_EVENT_BUFFER_FULL    BIT4
#define AT_EVENT_FIFO_OVF       BIT5
#define AT_EVENT_BREAK          BIT6
#define AT_EVENT_UNKNOWN        BIT7

// ML307 使用 UART0，映射到 GPIO43/44
#define UART_NUM                UART_NUM_0

// AT命令参数值结构
struct AtArgumentValue {
    enum class Type { String, Int, Double };
    Type type;
    std::string string_value;
    int int_value;
    double double_value;
    
    std::string ToString() const {
        switch (type) {
            case Type::String:
                return "\"" + string_value + "\"";
            case Type::Int:
                return std::to_string(int_value);
            case Type::Double:
                return std::to_string(double_value);
            default:
                return "";
        }
    }
};

// 数据接收回调函数类型
typedef std::function<void(const std::string& command, const std::vector<AtArgumentValue>& arguments)> UrcCallback;

class AtUart {
public:
    // 构造函数
    AtUart(gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t dtr_pin = GPIO_NUM_NC);
    ~AtUart();

    /**
     * 一个 UART 只允许一个存活的 AtUart。所有 modem/HTTP/MQTT 对象共享
     * 同一个实例，最后一个引用释放时驱动才删除；下次再按需新建。
     * 这样不会出现“旧驱动还在、新实例 Initialize 提前返回、event group 为空”。
     */
    static std::shared_ptr<AtUart> GetShared(gpio_num_t tx_pin, gpio_num_t rx_pin,
                                             gpio_num_t dtr_pin = GPIO_NUM_NC);

    // 初始化和配置
    void Initialize();
    
    // 波特率管理：先 115200 握手，再 AT+IPR 调到目标速率
    bool SetBaudRate(int new_baud_rate);
    bool Connect115200ThenSetBaud(int runtime_baud);
    /** 只改 ESP32 侧 UART 波特率，不发 AT+IPR。软复位盲发时用。 */
    void ApplyHostBaudRate(int baud);
    int GetBaudRate() const { return baud_rate_; }
    /** 模组已允许串口空闲休眠。下一条 AT 会先发唤醒。 */
    void SetUartSleepArmed(bool armed);
    
    // 数据发送
    bool SendCommand(const std::string& command, size_t timeout_ms = 1000, bool add_crlf = true);
    bool SendCommandWithData(const std::string& command, size_t timeout_ms = 1000, bool add_crlf = true, const char* data = nullptr, size_t data_length = 0);
    /**
     * Send a command and keep the AT transaction lock until the named URC
     * arrives. This prevents another command from consuming/interleaving with
     * a delayed result URC (for example +MLBSLOC).
     */
    bool SendCommandAndWaitUrc(const std::string& command,
                               const std::string& urc_command,
                               std::vector<AtArgumentValue>& arguments,
                               size_t command_timeout_ms = 3000,
                               size_t urc_timeout_ms = 30000,
                               int* cme_error_code = nullptr,
                               std::function<bool()> cancel_wait = nullptr);
    const std::string& GetResponse() const { return response_; }
    int GetCmeErrorCode() const { return cme_error_code_; }
    
    // 回调管理
    std::list<UrcCallback>::iterator RegisterUrcCallback(UrcCallback callback);
    void UnregisterUrcCallback(std::list<UrcCallback>::iterator iterator);
    
    // 控制接口
    void SetDtrPin(bool high);
    bool IsInitialized() const { return initialized_; }

    std::string EncodeHex(const std::string& data);
    std::string DecodeHex(const std::string& data);
    void EncodeHexAppend(std::string& dest, const char* data, size_t length);
    void DecodeHexAppend(std::string& dest, const char* data, size_t length);

private:
    // 配置参数
    gpio_num_t tx_pin_;
    gpio_num_t rx_pin_;
    gpio_num_t dtr_pin_;
    uart_port_t uart_num_;
    int baud_rate_;
    bool initialized_;
    bool uart_sleep_armed_ = false;
    int cme_error_code_ = 0;
    std::string response_;
    bool wait_for_response_ = false;
    std::mutex command_mutex_;
    std::mutex mutex_;
    
    // FreeRTOS 对象
    TaskHandle_t event_task_handle_ = nullptr;
    TaskHandle_t receive_task_handle_ = nullptr;
    QueueHandle_t event_queue_handle_;
    EventGroupHandle_t event_group_handle_;
    
    std::string rx_buffer_;
    
    // 回调函数
    std::list<UrcCallback> urc_callbacks_;
    
    // 内部方法
    void EventTask();
    void ReceiveTask();
    bool ParseResponse();
    bool DetectBaudRate();
    bool ProbeAt(int baud, int timeout_ms);
    bool TrySetIpr(int target_baud);
    static int NextLowerFixedBaud(int baud);
    // 处理 AT 命令
    void HandleCommand(const char* command);
    // 处理 URC
    void HandleUrc(const std::string& command, const std::vector<AtArgumentValue>& arguments);
    bool SendCommandWithDataLocked(const std::string& command, size_t timeout_ms,
                                   bool add_crlf, const char* data, size_t data_length);
    void WakeIfUartSleepingLocked();
    bool SendData(const char* data, size_t length);
};

#endif // _AT_UART_H_
