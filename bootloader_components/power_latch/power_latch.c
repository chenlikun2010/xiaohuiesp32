#include "soc/soc.h"
#include "soc/io_mux_reg.h"
#include "soc/gpio_struct.h"

/*
 * 电源键只在按下期间维持供电。第二级 bootloader 一进来就把 FCA9555 的 P15
 * 拉高，不等应用启动。应用里再拉已经晚了，松手就会掉电。
 *
 * bootloader_before_init 时不能依赖 BSS 和 flash cache，只碰寄存器。
 */

#define LATCH_SCL 12
#define LATCH_SDA 13
#define LATCH_ADDR_W 0x40
#define LATCH_P15 (1U << 13)
/* P16 复位、P17 开机。高电平会把模块脚拉低。读失败时输出寄存器按 0xFFFF
 * 写回，这两位不能跟着变高，否则重启进 4G 时模块被按住复位或关机。 */
#define LATCH_4G ((1U << 14) | (1U << 15))

void bootloader_hooks_include(void)
{
}

static void latch_delay(void)
{
    for (volatile int i = 0; i < 100; i++) {
    }
}

static void pin_prepare(uint32_t pin)
{
    PIN_FUNC_SELECT(IO_MUX_GPIO0_REG + (pin * 4), PIN_FUNC_GPIO);
    PIN_INPUT_ENABLE(IO_MUX_GPIO0_REG + (pin * 4));
    REG_SET_BIT(IO_MUX_GPIO0_REG + (pin * 4), FUN_PU);
    GPIO.pin[pin].pad_driver = 1;
    GPIO.out_w1tc = (1U << pin);
    GPIO.enable_w1tc = (1U << pin);
}

static void pin_low(uint32_t pin)
{
    GPIO.out_w1tc = (1U << pin);
    GPIO.enable_w1ts = (1U << pin);
}

static void pin_release(uint32_t pin)
{
    GPIO.enable_w1tc = (1U << pin);
}

static void i2c_start(void)
{
    pin_release(LATCH_SDA);
    pin_release(LATCH_SCL);
    latch_delay();
    pin_low(LATCH_SDA);
    latch_delay();
    pin_low(LATCH_SCL);
}

static void i2c_stop(void)
{
    pin_low(LATCH_SDA);
    latch_delay();
    pin_release(LATCH_SCL);
    latch_delay();
    pin_release(LATCH_SDA);
    latch_delay();
}

static int i2c_write_byte(uint8_t byte)
{
    for (int bit = 7; bit >= 0; bit--) {
        if (byte & (1U << bit)) {
            pin_release(LATCH_SDA);
        } else {
            pin_low(LATCH_SDA);
        }
        latch_delay();
        pin_release(LATCH_SCL);
        latch_delay();
        pin_low(LATCH_SCL);
    }
    pin_release(LATCH_SDA);
    latch_delay();
    pin_release(LATCH_SCL);
    latch_delay();
    int ack = ((GPIO.in >> LATCH_SDA) & 1U) == 0;
    pin_low(LATCH_SCL);
    return ack;
}

static uint8_t i2c_read_byte(int ack)
{
    uint8_t byte = 0;
    pin_release(LATCH_SDA);
    for (int bit = 7; bit >= 0; bit--) {
        latch_delay();
        pin_release(LATCH_SCL);
        latch_delay();
        if ((GPIO.in >> LATCH_SDA) & 1U) {
            byte |= (uint8_t)(1U << bit);
        }
        pin_low(LATCH_SCL);
    }
    if (ack) {
        pin_low(LATCH_SDA);
    } else {
        pin_release(LATCH_SDA);
    }
    latch_delay();
    pin_release(LATCH_SCL);
    latch_delay();
    pin_low(LATCH_SCL);
    pin_release(LATCH_SDA);
    return byte;
}

static int i2c_write16(uint8_t reg, uint16_t value)
{
    i2c_start();
    int ok = i2c_write_byte(LATCH_ADDR_W) &&
             i2c_write_byte(reg) &&
             i2c_write_byte((uint8_t)value) &&
             i2c_write_byte((uint8_t)(value >> 8));
    i2c_stop();
    return ok;
}

static int i2c_read16(uint8_t reg, uint16_t *value)
{
    i2c_start();
    if (!i2c_write_byte(LATCH_ADDR_W) || !i2c_write_byte(reg)) {
        i2c_stop();
        return 0;
    }
    i2c_start();
    if (!i2c_write_byte(LATCH_ADDR_W | 1)) {
        i2c_stop();
        return 0;
    }
    uint8_t lo = i2c_read_byte(1);
    uint8_t hi = i2c_read_byte(0);
    i2c_stop();
    *value = (uint16_t)lo | ((uint16_t)hi << 8);
    return 1;
}

static void latch_power_now(void)
{
    pin_prepare(LATCH_SCL);
    pin_prepare(LATCH_SDA);

    for (int kick = 0; kick < 9; kick++) {
        pin_low(LATCH_SCL);
        latch_delay();
        pin_release(LATCH_SCL);
        latch_delay();
    }
    i2c_stop();

    for (int try = 0; try < 8; try++) {
        uint16_t out = 0xFFFF;
        uint16_t cfg = 0xFFFF;
        i2c_read16(0x02, &out);
        i2c_read16(0x06, &cfg);
        out |= LATCH_P15;
        out &= (uint16_t)~LATCH_4G;
        cfg &= (uint16_t)~(LATCH_P15 | LATCH_4G);
        if (i2c_write16(0x02, out) && i2c_write16(0x06, cfg)) {
            break;
        }
        for (volatile int i = 0; i < 4000; i++) {
        }
    }

    pin_release(LATCH_SCL);
    pin_release(LATCH_SDA);
    GPIO.pin[LATCH_SCL].pad_driver = 0;
    GPIO.pin[LATCH_SDA].pad_driver = 0;
}

void bootloader_before_init(void)
{
    latch_power_now();
}

void bootloader_after_init(void)
{
    latch_power_now();
}
