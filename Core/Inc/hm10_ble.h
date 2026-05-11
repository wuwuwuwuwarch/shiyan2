#ifndef __HM10_BLE_H
#define __HM10_BLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include "positioning.h"

// UART缓冲区大小
#define HM10_RX_BUFFER_SIZE     2048
#define HM10_TX_BUFFER_SIZE     128

// 信标名称最大长度
#define BEACON_NAME_MAX_LEN     32

// HM-10 AT指令 - 标准CC2541指令集
#define HM10_CMD_AT             "AT"                    // 测试通信
#define HM10_CMD_RESET          "AT+RESET"              // 复位模块
#define HM10_CMD_VERSION        "AT+VERSION?"           // 查询版本
#define HM10_CMD_ADDR           "AT+ADDR?"              // 查询MAC地址
#define HM10_CMD_MODE           "AT+MODE?"              // 查询工作模式
#define HM10_CMD_MODE_SET       "AT+MODE1"              // 设置为主模式（主机模式）
#define HM10_CMD_ROLE           "AT+ROLE?"              // 查询角色
#define HM10_CMD_ROLE_SET       "AT+ROLE1"              // 设置为中央设备（Master）
#define HM10_CMD_IMME           "AT+IMME?"              // 查询启动模式
#define HM10_CMD_IMME_SET       "AT+IMME1"              // 设置为AT模式启动（不自动连接）
#define HM10_CMD_SHOW3          "AT+SHOW3"              // 扫描输出 RSSI 和 NAME
#define HM10_CMD_SCAN_DURATION  "AT+SCAN1"              // 设置主模式扫描时长为1秒
#define HM10_CMD_SCAN           "AT+DISC?"              // 扫描周围设备
#define HM10_CMD_SCAN_STOP      "AT+DISCE"              // 停止扫描

// 扫描响应解析状态
typedef enum {
    HM10_SCAN_IDLE = 0,
    HM10_SCAN_STARTED,
    HM10_SCAN_RECEIVING,
    HM10_SCAN_COMPLETE
} HM10_ScanState;

// 设备发现回调
typedef void (*HM10_DeviceFoundCallback)(const char *name, const char *addr, int8_t rssi);

// 初始化
uint8_t HM10_Init(UART_HandleTypeDef *huart);
void HM10_DeInit(void);

// 扫描控制
void HM10_StartScan(void);
void HM10_StopScan(void);
uint8_t HM10_IsScanning(void);
HM10_ScanState HM10_GetScanState(void);

// 数据处理
void HM10_ProcessData(void);
void HM10_UART_RxCallback(void);

// 命令发送
void HM10_SendCommand(const char *cmd);
void HM10_SendData(const uint8_t *data, uint16_t len);

// 解析扫描数据
void HM10_ParseScanData(const uint8_t *data, uint16_t len);

// 接收信息
uint32_t HM10_GetRxByteCount(void);
uint32_t HM10_GetRxLineCount(void);
uint32_t HM10_GetRxOverflowCount(void);
uint32_t HM10_GetLastParsedRssi(void);
const char *HM10_GetLastParsedName(void);
const char *HM10_GetDebugMessage(void);

// 设置回调
void HM10_SetDeviceFoundCallback(HM10_DeviceFoundCallback callback);

// 获取最后错误码
uint8_t HM10_GetLastError(void);

// ★ 新增：HM-10 看门狗检测和恢复（在主循环中定期调用）
void HM10_WatchdogCheck(void);

#ifdef __cplusplus
}
#endif

#endif /* __HM10_BLE_H */