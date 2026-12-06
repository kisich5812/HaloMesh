#ifndef HEADER_H
#define HEADER_H

#include <cstdint>

#define MAX_PACKET_LEN 255

// -------- Special addresses --------
constexpr uint16_t SERVICE_ADDR = 0x0000;
constexpr uint16_t BROADCAST_ADDR = 0xFFFF;

// -------- Message types --------
enum MSGType : uint8_t {
    USER_MSG = 0,
    RREQ_MSG,
    RREP_MSG,
    NODE_ANNOUNCE_MSG,
    NODE_LEAVE_MSG,
    ACK_MSG
};

// -------- Frame header --------
struct FrameHeader {
    uint16_t tx_addr;
    uint16_t rx_addr;

    uint8_t msg_count;
    uint8_t reserve;
};

// -------- Message header --------
struct MessageHeader {
    uint16_t src_addr;
    uint16_t dst_addr;

    uint8_t TTL;
    uint8_t seq_num;
    uint8_t data_len;
    uint8_t path_metric;

    uint16_t msg_type : 4;
    uint16_t ACK_REQ  : 1;
    uint16_t reserve  : 11;
};

// -------- Packet parameters --------
constexpr uint16_t MAX_FRAME_CONTENT_LEN = MAX_PACKET_LEN - sizeof(FrameHeader);
constexpr uint16_t MAX_MSG_DATA_LEN = MAX_FRAME_CONTENT_LEN - sizeof(MessageHeader);

constexpr uint8_t PATH_METRIC_IDEAL = 255;
constexpr uint8_t DEFAULT_TTL = 16;

#endif
