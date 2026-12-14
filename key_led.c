/*
 * 按一下，灯就变 —— 按键控制 LED（HiHope NearLink DK-WS63 核心板）
 *
 * 硬件（依据 SDK 自带示例 + 核心板原理图）：
 *   按键       GPIO14，内部上拉，按下拉低（HiHope DK-WS63E 官方 button demo 用 GPIO14）
 *   三色灯     GPIO5 驱动核心板上的 SK6812（单线时序，非普通 GPIO 高低电平）
 *   交通灯红灯 GPIO7（插了交通灯扩展板才有，没插不影响）
 *
 * 设计要点：
 *   1) 独立任务 + 10ms 轮询，让出 CPU，不阻塞温湿度/屏幕/上云任务；
 *   2) 连续 20ms 电平一致才确认，抖动/轻按/重按都不误触发；
 *   3) 只在“松开 -> 按下”跳变时切一次，按住不放不会连续乱闪；
 *   4) 两状态翻转：按一次亮、再按一次灭（严格对应验收"按一次灯变，再按一次恢复"）；
 *      亮起颜色由 KEY_LED_ON_COLOR 配置，默认红，可按场景改成绿/蓝。
 */
#include "pinctrl.h"
#include "gpio.h"
#include "tcxo.h"
#include "soc_osal.h"
#include "common_def.h"
#include "watchdog.h"
#include "key_led.h"

/* ---------------- 按键 ---------------- */
#define KEY_PIN             GPIO_14          /* HiHope DK-WS63E 板载按键 */
#define KEY_PRESSED_LEVEL   GPIO_LEVEL_LOW    /* 内部上拉，按下为低 */

/* ---------------- 核心板三色灯 SK6812（GPIO5，复用功能 4） ---------------- */
#define RGB_PIN             5
#define RGB_PIN_MODE        4
#define RGB_BRIGHT          0x40      /* 亮度 0~255，太亮刺眼 */
#define KEY_LED_ON_COLOR    1         /* 亮起颜色：1=红 2=绿 3=蓝；按场景改这一行即可 */

/* SK6812 拉高 / 拉低寄存器（见 platform_core.h） */
#define RGB_REG_SET         0x44028030
#define RGB_REG_CLR         0x44028034

/* ---------------- 交通灯板红灯（可选，没插板子就不亮，不影响三色灯） ---------------- */
#define LED7_PIN            GPIO_07
#define LED7_ON_LEVEL       GPIO_LEVEL_LOW    /* 该板为低电平点亮 */

/* ---------------- 消抖 ---------------- */
#define KEY_POLL_MS         10
#define KEY_DEBOUNCE_CNT    2

#define KEY_LED_TASK_PRIO   20
#define KEY_LED_TASK_STACK  0x1800

/* tcxo.h 未声明该接口，按官方 tricolored 示例自行声明 */
extern errcode_t uapi_tcxo_delay_count(uint16_t ticks_delay);

static int g_state = 0;               /* 0=灭 1=亮（颜色见 KEY_LED_ON_COLOR） */

/* ---------- SK6812 单线时序（照官方 tricolored 示例，实测可用） ---------- */
static void rgb_pin_high(void)
{
    uapi_reg_setbit(RGB_REG_SET, RGB_PIN);
}

static void rgb_pin_low(void)
{
    uapi_reg_setbit(RGB_REG_CLR, RGB_PIN);
}

/* 逻辑 1：高电平约 8 个 tcxo 计数 */
static void sk6812_send_one(void)
{
    rgb_pin_high();
    uapi_tcxo_delay_count(8);
    rgb_pin_low();
    uapi_tcxo_delay_us(2);
}

/* 逻辑 0：高电平很短（读 7 次寄存器 ≈ 350ns） */
static void sk6812_send_zero(void)
{
    uint32_t preg = 0;
    preg = preg;
    rgb_pin_high();
    for (int i = 0; i < 7; i++) {
        uapi_reg_read32(RGB_REG_SET, preg);
    }
    rgb_pin_low();
    uapi_tcxo_delay_us(2);
}

/* 一个字节，高位先发 */
static void sk6812_send_byte(uint8_t data)
{
    for (int i = 7; i >= 0; i--) {
        if ((data >> i) & 0x1) {
            sk6812_send_one();
        } else {
            sk6812_send_zero();
        }
    }
}

/* 一帧颜色，SK6812 的顺序是 G -> R -> B */
static void sk6812_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    sk6812_send_byte(g);
    sk6812_send_byte(r);
    sk6812_send_byte(b);
    uapi_tcxo_delay_us(120);          /* >80us 复位，让灯锁存颜色 */
}

static void rgb_init(void)
{
    uapi_pin_set_mode(RGB_PIN, RGB_PIN_MODE);
    uapi_gpio_set_dir(RGB_PIN, GPIO_DIRECTION_OUTPUT);
    rgb_pin_low();
    uapi_tcxo_delay_us(100);          /* 上电先保持低电平 >80us */
}

/* ---------- 交通灯板红灯（可选） ---------- */
static void led7_init(void)
{
    uapi_pin_set_mode(LED7_PIN, HAL_PIO_FUNC_GPIO);
    uapi_gpio_set_dir(LED7_PIN, GPIO_DIRECTION_OUTPUT);
    uapi_gpio_set_val(LED7_PIN, (LED7_ON_LEVEL == GPIO_LEVEL_LOW) ? GPIO_LEVEL_HIGH : GPIO_LEVEL_LOW);
}

static void led7_apply(int on)
{
    if (on) {
        uapi_gpio_set_val(LED7_PIN, LED7_ON_LEVEL);  //亮：输出设定电平
    } else {
        uapi_gpio_set_val(LED7_PIN, (LED7_ON_LEVEL == GPIO_LEVEL_LOW) ? GPIO_LEVEL_HIGH : GPIO_LEVEL_LOW); //灭：输出相反电平
    }
}

/* ---------- 按键 ---------- */
static void key_init(void)
{
    uapi_pin_set_mode(KEY_PIN, HAL_PIO_FUNC_GPIO);  //把GPIO13配成普通GPIO
    uapi_pin_set_pull(KEY_PIN, PIN_PULL_TYPE_UP);  //内部上拉，松开为高电平
    uapi_gpio_set_dir(KEY_PIN, GPIO_DIRECTION_INPUT);  //设置输入方向，用来读电平
}

/* 按状态刷新灯光：三色灯 + 交通灯板红灯（若插了） */
static void led_apply_state(void)
{
    if (g_state == 0) {                        /* 灭：按第二次回到这里 */
        sk6812_set_rgb(0, 0, 0);
        led7_apply(0);                         //g_state=0；灭
    } else {                                   /* 亮：颜色由 KEY_LED_ON_COLOR 决定 */
#if (KEY_LED_ON_COLOR == 2)
        sk6812_set_rgb(0, RGB_BRIGHT, 0);      /* 绿 */
#elif (KEY_LED_ON_COLOR == 3)
        sk6812_set_rgb(0, 0, RGB_BRIGHT);      /* 蓝 */
#else
        sk6812_set_rgb(RGB_BRIGHT, 0, 0);      /* 红（默认） */
#endif
        led7_apply(1);  //核心板红灯点亮
    }
}

/* 按键扫描任务：独立线程，10ms 轮询，不阻塞其他任务 */
static void *key_led_task(const char *arg)
{
    unused(arg);

    int stable;
    int last_raw;
    int cnt = 0;
    int pressed;

    rgb_init();
    led7_init();
    key_init();
    g_state = 0;
    led_apply_state();

    osal_msleep(50);                  /* 等上电稳定 */

    /* 用当前真实电平做基准，避免“开机就按着键”被当成一次按下 */
    stable = (uapi_gpio_get_val(KEY_PIN) == KEY_PRESSED_LEVEL) ? 1 : 0;
    last_raw = stable;

    while (1) {
        pressed = (uapi_gpio_get_val(KEY_PIN) == KEY_PRESSED_LEVEL) ? 1 : 0;

        if (pressed == last_raw) {
            if (cnt < KEY_DEBOUNCE_CNT) {
                cnt++;
            }
        } else {
            last_raw = pressed;
            cnt = 0;
        }

        /* 稳定 20ms 且与已确认状态不同，才算一次真实动作 */
        if ((cnt >= KEY_DEBOUNCE_CNT) && (pressed != stable)) {
            stable = pressed;
            if (stable == 1) {        /* 只在按下这一沿切换 */
                g_state = (g_state + 1) % 2;   /* 0<->1 翻转：按一次亮，再按一次灭 */
                led_apply_state();
                osal_printk("[KEY_LED] pressed, state = %d\r\n", g_state);
            }
        }

        (void)uapi_watchdog_kick();   /* 喂狗：防止 WDT 中断触发导致系统反复复位 */
        osal_msleep(KEY_POLL_MS);
    }
    return NULL;
}

/* 供主程序调用：只调一次，内部自建按键任务 */
void KeyLed_Init(void)
{
    osal_task *handle = NULL;

    osal_kthread_lock();
    handle = osal_kthread_create((osal_kthread_handler)key_led_task, 0, "KeyLedTask", KEY_LED_TASK_STACK);
    if (handle != NULL) {
        osal_kthread_set_priority(handle, KEY_LED_TASK_PRIO);
        osal_kfree(handle);
    } else {
        osal_printk("[KEY_LED] create task failed\r\n");
    }
    osal_kthread_unlock();
}