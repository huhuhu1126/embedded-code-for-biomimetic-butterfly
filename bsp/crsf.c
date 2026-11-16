#include "crsf.h"
#include "usart.h"
#include <string.h>

// 环形缓冲区
static uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;

// 解析器状态
static uint8_t frame_buf[CRSF_FRAME_MAX];
static uint8_t frame_len = 0;
static uint8_t frame_index = 0;

// 遥控器通道值 (16通道)
static uint16_t rc_channels[16] = {0};

// 状态映射 
volatile uint8_t crsf_state = 2;  // 默认滑翔

// CRC8 计算（多项式 0xD5，初始 0）
static uint8_t crc8_dvb_s2(uint8_t crc, uint8_t a) {
    crc ^= a;
    for (int i = 0; i < 8; i++) {
        if (crc & 0x80)
            crc = (crc << 1) ^ 0xD5;
        else
            crc = (crc << 1);
    }
    return crc;
}

static uint8_t crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        crc = crc8_dvb_s2(crc, data[i]);
    }
    return crc;
}

// 提取第 ch 个 11 位通道值（小端）
static uint16_t get_channel(const uint8_t *data, uint8_t ch) {
    uint16_t byte_offset = (ch * 11) / 8;
    uint8_t bit_offset = (ch * 11) % 8;
    uint32_t val = (data[byte_offset] >> bit_offset) |
                   (data[byte_offset+1] << (8-bit_offset)) |
                   (data[byte_offset+2] << (16-bit_offset));
    return val & 0x07FF;
}

// 处理一帧有效数据
static void process_frame(const uint8_t *buf, uint8_t len) {
    if (len < 4) return;
    if (buf[0] != 0xC8) return;         // 帧头错误
    uint8_t type = buf[2];
    if (type == CRSF_FRAMETYPE_RC_CHANNELS) {
        if (len >= 25) {                // 帧头1 + 长度1 + 类型1 + 22字节数据 + 1CRC = 26
            const uint8_t *data = buf + 3;
            for (int i = 0; i < 16; i++) {
                rc_channels[i] = get_channel(data, i);
            }
            // 根据通道值映射状态（根据你的遥控器设置调整）
            // 假设通道1 (ch0) 用于模式选择，通道2 (ch1) 用于转弯
            uint16_t ch0 = rc_channels[0];
            uint16_t ch1 = rc_channels[1];
            if (ch0 > 1500) {
                crsf_state = 0;   // 展翅立翅
            } else if (ch0 < 500) {
                crsf_state = 2;   // 滑翔
            } else if (ch1 > 1500) {
                crsf_state = 3;   // 左转
            } else if (ch1 < 500) {
                crsf_state = 4;   // 右转
            } else {
                // 保持原状态
            }
        }
    }
}

// 向环形缓冲区写入一个字节（在 DMA 中断中调用）
void CRSF_PutByte(uint8_t data) {
    uint16_t next = (rx_head + 1) % RX_BUF_SIZE;
    if (next != rx_tail) {  // 未满
        rx_buf[rx_head] = data;
        rx_head = next;
    } else {
        // 缓冲区满，丢弃数据（可加错误计数）
    }
}

// 从环形缓冲区读取一个字节（若无数据返回 -1）
static int CRSF_GetByte(void) {
    if (rx_head == rx_tail) return -1;
    uint8_t data = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
    return data;
}

// 解析状态机（每次从缓冲区取一个字节处理）
void CRSF_Process(void) {
    int byte;
    while ((byte = CRSF_GetByte()) != -1) {
        uint8_t b = (uint8_t)byte;
        // 状态机
        if (frame_index == 0 && b != 0xC8) {
            continue;  // 等待帧头
        }
        frame_buf[frame_index++] = b;
        if (frame_index == 2) {
            // 第二个字节是帧长（包含帧头、长度、类型、数据、CRC）
            frame_len = b;
            if (frame_len < 4 || frame_len > CRSF_FRAME_MAX) {
                // 无效帧长，复位
                frame_index = 0;
                frame_len = 0;
                continue;
            }
        }
        if (frame_index >= frame_len) {
            // 收到完整帧
            uint8_t recv_crc = frame_buf[frame_len - 1];
            uint8_t calc_crc = crc8(frame_buf, frame_len - 1);
            if (calc_crc == recv_crc) {
                process_frame(frame_buf, frame_len);
            }
            // 复位，准备下一帧
            frame_index = 0;
            frame_len = 0;
        }
    }
}

// 初始化（应在外设初始化后调用）
void CRSF_Init(void) {
    // 清空环形缓冲区
    rx_head = 0;
    rx_tail = 0;
    frame_index = 0;
    frame_len = 0;
    memset(rc_channels, 0, sizeof(rc_channels));
}

// 获取通道值
uint16_t CRSF_GetChannel(uint8_t ch) {
    if (ch < 16) return rc_channels[ch];
    return 0;
}
