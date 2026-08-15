/*
 * SPDX-FileCopyrightText: 2010-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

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

static twai_handle_t twai_bus_0;
static twai_handle_t twai_bus_1;

static void twai_receive_task_0(void *arg);
static void twai_receive_task_1(void *arg);

static esp_err_t initChip();
static esp_err_t initTwai();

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
    twai_message_t twai_msg_0_447 = {
        .identifier = 0x447,            // 消息ID, 本例中使用标准帧ID
        .extd = 0,                      // 0: 标准帧 (11位ID), 1: 扩展帧 (29位ID)
        .rtr = 0,                       // 0: 数据帧, 1: 远程帧
        .data_length_code = 8,          // 数据长度，单位: 字节
        // .ss = 0,                      // 默认0，自动重试
    };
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
        
        if (msg.identifier == 0x449 || msg.identifier == 0x444 || msg.identifier == 0x181 || msg.identifier == 0x244) {
            // ESP_LOGI(TAG, "Received message with ID 0x%lX, ignoring.", msg.identifier);
            continue; // 忽略的消息
        }
        //不直接转发447，缓存
        if (msg.identifier == 0x447 && msg.data_length_code == 8) {
            // 在这里处理ID为0x447的消息
            twai_msg_0_447.data[0] = msg.data[0]; // 将接收到的消息数据复制到新的消息中
            twai_msg_0_447.data[1] = msg.data[1]; 
            twai_msg_0_447.data[2] = msg.data[2];
            twai_msg_0_447.data[3] = msg.data[3];
            twai_msg_0_447.data[4] = msg.data[4];
            twai_msg_0_447.data[5] = msg.data[5];
            twai_msg_0_447.data[6] = msg.data[6];
            twai_msg_0_447.data[7] = msg.data[7];
            continue; // 忽略ID为0x447的消息
        }
        //在12D中转发447报文
        if (msg.identifier == 0x12D) {
            twai_transmit_v2(twai_bus_1, &twai_msg_0_447, pdMS_TO_TICKS(0));
        }
        //倒车雷达报文
        if (msg.identifier == 0x1D0 && msg.data_length_code == 8) {
            // ESP_LOGI(TAG, "Received message with ID 0x1D0, processing.");
            // 在这里处理ID为0x1D0的消息
            msg.data[5] = 0xEE; // 修改数据的第6个字节为0xEE 倒车辅助报文中填充前中雷达信息
        }
        //方控按钮报文
        if (msg.identifier == 0x4A8 && msg.data_length_code == 8) {
            ESP_LOGI(TAG, "Received message with ID 0x4A8, processing.");
            // 在这里处理ID为0x4A8的消息
            if (msg.data[0] == 0x01) {
                if (msg.data[1] == 0x16) { //长按影像按钮，发送旋转报文
                    //TODO: 发送旋转报文
                    ESP_LOGI(TAG, "Send range message , processing.");
                    msg.identifier = 0x4F5; // 修改ID为0x4E9
                    msg.data[0] = 0x01; 
                    msg.data[1] = 0x15; 
                    msg.data[2] = 0x00; 
                    msg.data[3] = 0x01; 
                    msg.data[4] = 0x00; 
                    msg.data[5] = 0x00; 
                    msg.data[6] = 0x00; 
                    msg.data[7] = 0x55; 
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
                }
                if (msg.data[1] == 0x10)  //短按模式按钮，屏蔽
                    continue; // 忽略短按模式按钮的消息
            }
        }
        
        twai_transmit_v2(twai_bus_1, &msg, pdMS_TO_TICKS(0));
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