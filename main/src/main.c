#include <stdio.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_system.h"
#include "esp_log.h"

#include "driver/gpio.h"
#include "driver/twai.h"

#define BLINK_GPIO GPIO_NUM_15
#define CAN_RX0 GPIO_NUM_2
#define CAN_TX0 GPIO_NUM_3
#define CAN_RX1 GPIO_NUM_4
#define CAN_TX1 GPIO_NUM_5
#define TAG "MAIN"

#define MEDIA_MODE 0x01
#define TEMP_FAN_MODE 0x02
#define AC_CONTROL_MODE 0x03

#define BYD_AC_CONTROL_1_CAN_ID  0x4ED //空调控制 {内外循环, 空调模式, 温度加减}
#define BYD_AC_CONTROL_2_CAN_ID  0x1DE //空调控制 {压缩机控制, 风向控制, 风速控制}
#define BYD_AC_STATUS_CAN_ID     0x13B //空调状态

#define BUTTON_UP           0x07    //短按上按钮
#define BUTTON_DOWN         0x0A    //短按下按钮
#define BUTTON_UP_LONG      0x08    //长按上按钮
#define BUTTON_DOWN_LONG    0x0B    //长按下按钮
#define BUTTON_PLUS         0x01    //短按加按钮
#define BUTTON_MINUS        0x04    //短按减按钮

#define BUTTON_LEFT             0x18    //短按左按钮
#define BUTTON_RIGHT            0x1B    //短按右按钮
#define BUTTON_FRONT            0x1E    //短按前按钮
#define BUTTON_BACK             0x21    //短按后按钮
#define BUTTON_LEFT_LONG        0x19    //长按左按钮
#define BUTTON_RIGHT_LONG       0x1C    //长按右按钮
#define BUTTON_FRONT_LONG       0x1F    //长按前按钮
#define BUTTON_BACK_LONG        0x22    //长按后按钮

static twai_handle_t twai_bus_0;
static twai_handle_t twai_bus_1;
static twai_message_t media_static_msg = {
    .extd = 0, // 标准帧
    .rtr = 0, // 数据帧
    .identifier = 0x3DE, // 多功能方控状态报文ID
    .data_length_code = 8,
    .data = {0x03, 0x55, MEDIA_MODE, 0x01, 0x00, 0x00, 0x00, 0x55}, // 多功能方控状态报文数据
};
static bool ig2 = false; //车辆是否启动

static void twai_receive_task_0(void *arg);
static void twai_receive_task_1(void *arg);
static void twai_send_media_static_task(void *arg);

#define BYD_AC_CONTROL_CLOSE            0x01 //自动空调关闭命令
#define BYD_AC_CONTROL_AUTO             0x02 //自动空调自动命令
#define BYD_AC_CONTROL_FRONT_DEFROSTER  0x03 //自动空调除霜命令
#define BYD_AC_CONTROL_VENTILATE        0x04 //自动空调通风命令

#define BYD_AC_INTERNAL_CIRCULATION     0x02 //内循环标记
#define BYD_AC_EXTERNAL_CIRCULATION     0x01 //外循环标记

static uint8_t hex2 = 0x55;     //0xAA
static uint8_t fan_speed = 0;   //当前风速
static uint8_t cycle_mode = BYD_AC_INTERNAL_CIRCULATION;    //内循环状态

static esp_err_t byd_ac_frame_send(uint32_t id, uint8_t *data);
static void changeHex2(void);
static void byd_can_ac_left_temp_up(void);
static void byd_can_ac_left_temp_down(void);
static void byd_can_ac_fan_speed_up(void);
static void byd_can_ac_fan_speed_down(void);
static void byd_can_ac_control_mode(uint8_t mode);
static void byd_can_ac_internal_cycle_mode(void);
static void byd_can_ac_external_cycle_mode(void);

static esp_err_t initChip();
static esp_err_t initTwai();

//发送空调控制报文
static esp_err_t byd_ac_frame_send(uint32_t id, uint8_t *data) {
    if (!ig2)
        return ESP_OK;

    twai_message_t message = {
        .identifier = id,            // 消息ID, 本例中使用标准帧ID
        .extd = 0,                      // 0: 标准帧 (11位ID), 1: 扩展帧 (29位ID)
        .rtr = 0,                       // 0: 数据帧, 1: 远程帧
        .data_length_code = 8,          // 数据长度，单位: 字节
        // .ss = 0,                      // 默认0，自动重试
    };
    memcpy(message.data, data, 8);
    return twai_transmit_v2(twai_bus_0, &message, pdMS_TO_TICKS(0));
}

static void changeHex2(void) {
    if (hex2 == 0x55)
        hex2 = 0xAA;
    else
        hex2 = 0x55;
}

//左区温度加 需要交替Hex2 BYD_AC_CONTROL_1_CAN_ID
static void byd_can_ac_left_temp_up(void) {
    changeHex2();
    uint8_t data[8] = {
        0xFF, 0x09, hex2, 0xFF, 
        0xFF, 0xFF, 0xFF, 0x00,
    };
    ESP_LOGI(TAG, "Sending left temp up command");
    byd_ac_frame_send(BYD_AC_CONTROL_1_CAN_ID, data);
}

//左区温度减 需要交替Hex2 BYD_AC_CONTROL_1_CAN_ID
static void byd_can_ac_left_temp_down(void) {
    changeHex2();
    uint8_t data[8] = {
        0xFF, 0x0A, hex2, 0xFF,
        0xFF, 0xFF, 0xFF, 0x00,
    };
    ESP_LOGI(TAG, "Sending left temp down command");
    byd_ac_frame_send(BYD_AC_CONTROL_1_CAN_ID, data);
}

//0x1DE BYD_AC_CONTROL_2_CAN_ID
//鼓风机风速加 BYD_AC_CONTROL_2_CAN_ID
static void byd_can_ac_fan_speed_up() {
    if (fan_speed == 0)
        return;
    uint8_t speed = fan_speed + 1;
    if (speed > 7)
        speed = 7;
    uint8_t data[8] = {
        (speed << 4) & 0xF0, 
        0x00, 0x00, 0x00, 
        0x00, 0x00, 0x00, 0x00, 
    };
    ESP_LOGI(TAG, "Sending fan speed up command");
    byd_ac_frame_send(BYD_AC_CONTROL_2_CAN_ID, data);
}

//鼓风机风速减 BYD_AC_CONTROL_2_CAN_ID
static void byd_can_ac_fan_speed_down() {
    if (fan_speed == 0)
        return;
    uint8_t speed = fan_speed - 1;
    if (speed < 1)
        speed = 1;
    uint8_t data[8] = {
        (speed << 4) & 0xF0, 
        0x00, 0x00, 0x00, 
        0x00, 0x00, 0x00, 0x00, 
    };
    ESP_LOGI(TAG, "Sending fan speed down command");
    byd_ac_frame_send(BYD_AC_CONTROL_2_CAN_ID, data);
}

//设置内循环 BYD_AC_CONTROL_1_CAN_ID
static void byd_can_ac_internal_cycle_mode(void) {
    if (cycle_mode == BYD_AC_INTERNAL_CIRCULATION)
        return;
    changeHex2();
    uint8_t data[8] = {
        0xFF, 0x23, hex2, 0xFF, 
        0xFF, 0xFF, 0xFF, 0x00, 
    };
    byd_ac_frame_send(BYD_AC_CONTROL_1_CAN_ID, data);
}

//设置外循环 BYD_AC_CONTROL_1_CAN_ID
static void byd_can_ac_external_cycle_mode(void) {
    if (cycle_mode == BYD_AC_EXTERNAL_CIRCULATION)
        return;
    changeHex2();
    uint8_t data[8] = {
        0xFF, 0x23, hex2, 0xFF, 
        0xFF, 0xFF, 0xFF, 0x00, 
    };
    byd_ac_frame_send(BYD_AC_CONTROL_1_CAN_ID, data);
}

//设置自动空调模式 需要交替Hex2 BYD_AC_CONTROL_1_CAN_ID & BYD_AC_CONTROL_2_CAN_ID
static void byd_can_ac_control_mode(uint8_t mode) {
    uint8_t data[8] = {
        0xFF, 0x00, 0x00, 0xFF, 
        0xFF, 0xFF, 0xFF, 0x00, 
    };
    switch (mode) {
        case BYD_AC_CONTROL_CLOSE:
            data[1] = 0X01;
            break;
        case BYD_AC_CONTROL_AUTO:
            data[1] = 0X02;
            break;
        case BYD_AC_CONTROL_FRONT_DEFROSTER:
            data[1] = 0X03;
            break;
        case BYD_AC_CONTROL_VENTILATE:
            data[0] = 0X00;
            data[1] = 0X00;
            data[2] = 0X00;
            data[3] = 0X00;
            data[4] = 0X00;
            data[5] = 0X00;
            data[6] = 0X00;
            data[7] = 0X04;
            byd_ac_frame_send(BYD_AC_CONTROL_2_CAN_ID, data);
            return;
        default:
            return;
    }
    changeHex2();
    data[2] = hex2;
    ESP_LOGI(TAG, "Sending AC control mode command: %d", mode);
    byd_ac_frame_send(BYD_AC_CONTROL_1_CAN_ID, data);
}

void app_main(void) {
    ESP_LOGI(TAG, "Hello world!\n");
    if (initChip() != ESP_OK
        || initTwai() != ESP_OK ) {
        ESP_LOGE(TAG, "Init failed, Restart ESP32");
        esp_restart();
        return;
    }

    gpio_reset_pin(BLINK_GPIO);
    // 设置该引脚为输出模式
    gpio_set_direction(BLINK_GPIO, GPIO_MODE_OUTPUT);
    bool blink_int = false;
    while (1) {
        gpio_set_level(BLINK_GPIO, blink_int = !blink_int);
        vTaskDelay(1000 / portTICK_PERIOD_MS);
        if (!blink_int) {
            vTaskDelay(1000 / portTICK_PERIOD_MS);
        }
    }
}

//来自车辆的CAN总线0，接收报文，转发到CAN总线1
static void twai_receive_task_0(void *arg) {
    twai_message_t msg;
    uint8_t reboot_msg_fixed = 0x00;
    uint32_t alerts;
    while (1) {
        // 读取所有待处理的警报（非阻塞）
        esp_err_t ret = twai_receive_v2(twai_bus_0, &msg, pdMS_TO_TICKS(100));
        twai_read_alerts_v2(twai_bus_0, &alerts, pdMS_TO_TICKS(0));
        if (alerts & TWAI_ALERT_BUS_OFF) {
            ESP_LOGE(TAG, "TWAI bus 0 bus-off! System restart...");
            esp_restart();  // 直接重启
        }
        if (ret != ESP_OK)
            continue;
        // if (msg.rtr != 0)
        //     continue;
        if (msg.extd != 0)
            continue;
        // 忽略的消息ID
        if (msg.identifier == 0x449 || msg.identifier == 0x444 || msg.identifier == 0x181 || msg.identifier == 0x244)
            continue; 
        
        //获取总线上空调的FLAG信息
        if (msg.identifier == BYD_AC_CONTROL_1_CAN_ID) {
            hex2 = msg.data[2];
        }
        if (msg.identifier == BYD_AC_STATUS_CAN_ID) {
            cycle_mode = (msg.data[1] >> 4) & 0x03; // 获取内外循环信息
            fan_speed = (msg.data[2] >> 4) & 0x0F; // 获取风速信息
        }

        //倒车雷达报文
        if (msg.identifier == 0x1D0 && msg.data_length_code == 8) {
            // ESP_LOGI(TAG, "Received message with ID 0x1D0, processing.");
            // 在这里处理ID为0x1D0的消息
            msg.data[5] = 0xEE; // 修改数据的第6个字节为0xEE 倒车辅助报文中填充前中雷达信息
        }
        //方控按钮报文
        if (msg.identifier == 0x4A8 && msg.data_length_code == 8) {
            // 在这里处理ID为0x4A8的消息
            ESP_LOGI(TAG, "Received message with ID 0x4A8, processing.");
            if (msg.data[0] == 0x01) {
                if (msg.data[1] == 0x16) { //长按影像按钮，发送旋转报文
                    //TODO: 发送旋转报文
                    ESP_LOGI(TAG, "Send range message , processing.");
                    msg.identifier = 0x4A8; // 修改ID为0x4E9
                    msg.data[0] = 0x01; 
                    msg.data[1] = 0x25; 
                    msg.data[2] = 0x00; 
                    msg.data[3] = 0x00; 
                    msg.data[4] = 0x00; 
                    msg.data[5] = 0x00; 
                    msg.data[6] = 0x00; 
                    msg.data[7] = 0x00; 
                } else
                if (msg.data[1] == 0x11) { //长按模式按钮，发送重启报文
                    ESP_LOGI(TAG, "Send reboot message , processing.");
                    msg.identifier = 0x3DE; // 修改ID为0x4E9
                    msg.data[0] = 0x01; 
                    msg.data[1] = 0x01; 
                    msg.data[2] = 0x01; 
                    msg.data[3] = 0x15; 
                    msg.data[4] = 0x00; 
                    msg.data[5] = 0x00; 
                    msg.data[6] = 0x00; 
                    msg.data[7] = reboot_msg_fixed++; 
                } else
                if (msg.data[1] == 0x10) { //短按模式按钮，屏蔽
                    if (ig2 == false) { //车辆启动状态下才处理按钮控制
                        continue; //车辆未启动，屏蔽按钮控制
                    }
                    ESP_LOGI(TAG, "0x10 Button press detected, processing.");
                    if (media_static_msg.data[2] >= AC_CONTROL_MODE) {
                        media_static_msg.data[2] = MEDIA_MODE;
                    } else {
                        media_static_msg.data[2]++;
                    }
                    switch (media_static_msg.data[2]) {
                        case AC_CONTROL_MODE:
                            ESP_LOGI(TAG, "Switch to AC Control Mode");
                            break;
                        case TEMP_FAN_MODE:
                            ESP_LOGI(TAG, "Switch to Temp Fan Mode");
                            break;
                        case MEDIA_MODE:
                            ESP_LOGI(TAG, "Switch to Media Mode");
                            break;
                        default:
                            break;
                    }
                    twai_transmit_v2(twai_bus_0, &media_static_msg, pdMS_TO_TICKS(0));
                    continue; // 不将短按模式按钮的消息发到屏幕
                } else
                //不处于多媒体控制模式时 并且按下上下加减任意按钮
                if (media_static_msg.data[2] != MEDIA_MODE && 
                    (msg.data[1] == BUTTON_UP ||
                    msg.data[1] == BUTTON_DOWN ||
                    msg.data[1] == BUTTON_PLUS ||
                    msg.data[1] == BUTTON_MINUS)) { 
                    if (!ig2) { //车辆启动状态下才处理空调控制
                        continue; //车辆未启动，屏蔽空调控制
                    }
                    if (msg.data[1] == BUTTON_UP) { //短按上按钮
                        if (media_static_msg.data[2] == TEMP_FAN_MODE)
                            byd_can_ac_left_temp_up();
                        else if (media_static_msg.data[2] == AC_CONTROL_MODE)
                            byd_can_ac_control_mode(BYD_AC_CONTROL_AUTO);
                    } else if (msg.data[1] == BUTTON_DOWN) { //短按下按钮
                        if (media_static_msg.data[2] == TEMP_FAN_MODE)
                            byd_can_ac_left_temp_down();
                        else if (media_static_msg.data[2] == AC_CONTROL_MODE)
                            byd_can_ac_control_mode(BYD_AC_CONTROL_CLOSE);
                    } else if (msg.data[1] == BUTTON_PLUS) { //短按右按钮
                        if (media_static_msg.data[2] == TEMP_FAN_MODE)
                            byd_can_ac_fan_speed_up();
                        else if (media_static_msg.data[2] == AC_CONTROL_MODE)
                            byd_can_ac_control_mode(BYD_AC_CONTROL_FRONT_DEFROSTER);
                    } else if (msg.data[1] == BUTTON_MINUS) { //短按左按钮
                        if (media_static_msg.data[2] == TEMP_FAN_MODE)
                            byd_can_ac_fan_speed_down();
                        else if (media_static_msg.data[2] == AC_CONTROL_MODE)
                            byd_can_ac_control_mode(BYD_AC_CONTROL_VENTILATE);
                    }
                    continue; //短按音量加减和静音按钮，屏蔽 
                } else
                if (msg.data[1] == BUTTON_LEFT_LONG) {
                    if (ig2)
                        byd_can_ac_internal_cycle_mode();
                    continue; //屏蔽 
                } else
                if (msg.data[1] == BUTTON_RIGHT_LONG) {
                    if (ig2)
                        byd_can_ac_external_cycle_mode();
                    continue; //屏蔽 
                }
            }
        }
        // 启动报文
        if (msg.identifier == 0x12D) {
            ig2 = (msg.data[4] & 0x0C) == 0x0C; // 判断IG2是否为上电状态
        }
        twai_transmit_v2(twai_bus_1, &msg, pdMS_TO_TICKS(0));
    }
    vTaskDelete(NULL);
}

//定时发送方控状态
static void twai_send_media_static_task(void *arg) {
    while (1) {
        if (ig2)
            twai_transmit_v2(twai_bus_0, &media_static_msg, pdMS_TO_TICKS(0));
        vTaskDelay(pdMS_TO_TICKS(1000)); // 每秒发送一次
    }
    vTaskDelete(NULL);
}

//来自大屏的CAN总线1，接收报文，转发到CAN总线0
static void twai_receive_task_1(void *arg) {
    twai_message_t msg;
    uint8_t open_ac_msg[8] = {0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00};
    uint8_t switch_epb_msg0[8] = {0x01, 0x00, 0x03, 0xFF, 0x0FF, 0x00, 0x00, 0x00};
    uint8_t switch_epb_msg1[8] = {0x01, 0x00, 0x03, 0xFF, 0x0FF, 0x00, 0x00, 0x80};
    uint32_t alerts;
    while (1) {
        // 读取所有待处理的警报（非阻塞）
        esp_err_t ret = twai_receive_v2(twai_bus_1, &msg, pdMS_TO_TICKS(100));
        twai_read_alerts_v2(twai_bus_1, &alerts, pdMS_TO_TICKS(0));
        if (alerts & TWAI_ALERT_BUS_OFF) {
            ESP_LOGE(TAG, "TWAI bus 1 bus-off! System restart...");
            esp_restart();  // 直接重启
        }
        if (ret != ESP_OK)
            continue;
        // if (msg.rtr != 0)
        //     continue;
        if (msg.extd != 0)
            continue;
        if (msg.identifier == 0x4F5 && msg.data_length_code == 8) {
            if (memcmp(msg.data, switch_epb_msg0, 8) == 0 || memcmp(msg.data, switch_epb_msg1, 8) == 0) {
                ESP_LOGI(TAG, "Received message with ID 0x4F5 for epb, processing.");
                // 在这里处理ID为0x4F5的消息   倒车辅助开关报文
                msg.identifier = 0x4E9; // 修改ID为0x4E9
                msg.data[0] = 0x1B; 
                msg.data[1] = 0x1B; 
                msg.data[2] = 0x01; 
                msg.data[3] = 0x00; 
                msg.data[4] = 0x00; 
                msg.data[5] = 0x00; 
                msg.data[6] = 0x00; 
                msg.data[7] = 0x00; 
            } else {
                ESP_LOGI(TAG, "Received message with ID 0x4F5, but data does not match target. Ignoring.");
            }
        }
        if (msg.identifier == 0x1DE && msg.data_length_code == 8) {
            if (memcmp(msg.data, open_ac_msg, 8) == 0) {
                ESP_LOGI(TAG, "Received message with ID 0x1DE, processing.");
                // 数组匹配成功 开启空调按钮为通风
                // 在这里处理ID为0x1DE的消息
                msg.data[0] = 0x00; 
                msg.data[1] = 0x00; 
                msg.data[2] = 0x00; 
                msg.data[3] = 0x00; 
                msg.data[4] = 0x00; 
                msg.data[5] = 0x00; 
                msg.data[6] = 0x00; 
                msg.data[7] = 0x04;
            } 
        }
        twai_transmit_v2(twai_bus_0, &msg, pdMS_TO_TICKS(0));
    }
    vTaskDelete(NULL);
}

static esp_err_t initTwai() {
    //CAN接口基本配置
    ESP_LOGI(TAG, "Init TWAI Driver");
    twai_general_config_t g_config0 = {
        .controller_id = 0,
        .mode = TWAI_MODE_NORMAL , //TWAI_MODE_NORMAL / TWAI_MODE_NO_ACK / TWAI_MODE_LISTEN_ONLY
        .tx_io = CAN_TX0, //IO号
        .rx_io = CAN_RX0, //IO号
        .clkout_io = TWAI_IO_UNUSED, //io号，不用为-1
        .bus_off_io = TWAI_IO_UNUSED,//io号，不用为-1
        .tx_queue_len = 5, //发送队列长度，0-禁用发送队列
        .rx_queue_len = 5,//接收队列长度
        .alerts_enabled = TWAI_ALERT_ALL,  //警告标志 TWAI_ALERT_ALL 可开启所有警告
        .clkout_divider = 0,//1 to 14 , 0-不用
        .intr_flags = ESP_INTR_FLAG_LEVEL1//中断优先级
    };
    twai_general_config_t g_config1 = {
        .controller_id = 1,
        .mode = TWAI_MODE_NORMAL , //TWAI_MODE_NORMAL / TWAI_MODE_NO_ACK / TWAI_MODE_LISTEN_ONLY
        .tx_io = CAN_TX1, //IO号
        .rx_io = CAN_RX1, //IO号
        .clkout_io = TWAI_IO_UNUSED, //io号，不用为-1
        .bus_off_io = TWAI_IO_UNUSED,//io号，不用为-1
        .tx_queue_len = 5, //发送队列长度，0-禁用发送队列
        .rx_queue_len = 5,//接收队列长度
        .alerts_enabled = TWAI_ALERT_ALL,  //警告标志 TWAI_ALERT_ALL 可开启所有警告
        .clkout_divider = 0,//1 to 14 , 0-不用
        .intr_flags = ESP_INTR_FLAG_LEVEL1//中断优先级
    };
    //过滤器配置
    twai_filter_config_t f_config0 = {
        .acceptance_code = 0, //验证代码
        .acceptance_mask = 0xFFFFFFFF, //验证掩码 0xFFFFFFFF表示全部接收
        .single_filter = true//true：单过滤器模式 false：双过滤器模式
    };
    twai_filter_config_t f_config1 = {
        .acceptance_code = 0, //验证代码
        .acceptance_mask = 0xFFFFFFFF, //验证掩码 0xFFFFFFFF表示全部接收
        .single_filter = true//true：单过滤器模式 false：双过滤器模式
    };
    //CAN接口时序配置官方提供了1K to 1Mbps的常用配置
    twai_timing_config_t t_config0 = TWAI_TIMING_CONFIG_125KBITS(); //TWAI_TIMING_CONFIG_500KBITS()
    twai_timing_config_t t_config1 = TWAI_TIMING_CONFIG_125KBITS(); //TWAI_TIMING_CONFIG_500KBITS()

    ESP_ERROR_CHECK(twai_driver_install_v2(&g_config0, &t_config0, &f_config0, &twai_bus_0));
    ESP_LOGI(TAG, "TWAI 0 Driver installed");
    ESP_ERROR_CHECK(twai_driver_install_v2(&g_config1, &t_config1, &f_config1, &twai_bus_1));
    ESP_LOGI(TAG, "TWAI 1 Driver installed");
    
    ESP_ERROR_CHECK(twai_start_v2(twai_bus_0));
    ESP_LOGI(TAG, "TWAI 0 Driver started\n");
    ESP_ERROR_CHECK(twai_start_v2(twai_bus_1));
    ESP_LOGI(TAG, "TWAI 1 Driver started\n");

    xTaskCreatePinnedToCore(twai_receive_task_0, "TWAI_rx_0", 4096, NULL, 8, NULL, tskNO_AFFINITY); 
    xTaskCreatePinnedToCore(twai_send_media_static_task, "TWAI_tx_0", 4096, NULL, 8, NULL, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(twai_receive_task_1, "TWAI_rx_1", 4096, NULL, 8, NULL, tskNO_AFFINITY); 
    return ESP_OK;
}

static esp_err_t initChip() {
    /* Print chip information */
    ESP_LOGI(TAG, "Init Chip Info");
    esp_chip_info_t chip_info;
    esp_chip_info(&chip_info);
    ESP_LOGI(TAG, "This is %s chip with %d CPU core(s), %s%s%s%s, ",
           CONFIG_IDF_TARGET,
           chip_info.cores,
           (chip_info.features & CHIP_FEATURE_WIFI_BGN) ? "WiFi/" : "",
           (chip_info.features & CHIP_FEATURE_BT) ? "BT" : "",
           (chip_info.features & CHIP_FEATURE_BLE) ? "BLE" : "",
           (chip_info.features & CHIP_FEATURE_IEEE802154) ? ", 802.15.4 (Zigbee/Thread)" : "");
    unsigned major_rev = chip_info.revision / 100;
    unsigned minor_rev = chip_info.revision % 100;
    ESP_LOGI(TAG, "silicon revision v%d.%d, ", major_rev, minor_rev);
    uint32_t flash_size;
    if(esp_flash_get_size(NULL, &flash_size) != ESP_OK) {
        ESP_LOGE(TAG, "Get flash size failed");
        return ESP_ERR_FLASH_BASE;
    }
    ESP_LOGI(TAG, "%" PRIu32 "MB %s flash", flash_size / (uint32_t)(1024 * 1024),
           (chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "embedded" : "external");
    ESP_LOGI(TAG, "Minimum free heap size: %" PRIu32 " bytes\n", esp_get_minimum_free_heap_size());
    return ESP_OK;
}