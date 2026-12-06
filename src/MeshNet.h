#ifndef MESHNET_H
#define MESHNET_H

#include <cstdint>
#include "Header.h"
#include "Buffer.h"
#include "Table.h"
#include "PhysLayer.h"

constexpr uint8_t TX_CAPACITY = 20;
constexpr uint8_t RX_CAPACITY = 8;
constexpr uint8_t ACK_CAPACITY = 8;
constexpr uint32_t ACK_TIMEOUT_MS = 3000u;
constexpr uint32_t RREP_TIMEOUT_MS = 4000u;
constexpr uint8_t MAX_ACK_RETRIES = 3;
constexpr uint8_t MAX_RREP_RETRIES = 2;
constexpr uint16_t DEDUP_CACHE_CAPACITY = 50;
constexpr uint32_t DEDUP_TTL_MS = 30000u;
constexpr uint32_t ACK_DEDUP_TTL_MS = 12000u;

struct MeshRoute {
	uint16_t next_hop_addr;
	uint8_t iface_idx;
	uint8_t metric;
};

enum MeshNetErrors {
	MESHNET_OK = 0,
	MESHNET_NO_ROUTE = -1,
	MESHNET_NO_INTERFACE = -2,
	MESHNET_TX_BUFFER_ERROR = -3
};

enum MeshPollStatus : uint8_t {
	MESH_OK = 0,
	MESH_RECEIVED_DATA = 1,
	MESH_ERR_ACK_TIMEOUT = 2,
	MESH_ERR_NO_ROUTE = 3
};

// Cache

struct DedupEntry {
	uint32_t seq_num   : 8;
	uint32_t timestamp : 24;
	uint16_t src_addr  = SERVICE_ADDR;
	uint16_t reserved  = 0;
};

class DedupCache {
public:
	explicit DedupCache(uint32_t ttl_ms = DEDUP_TTL_MS) : ttl_ms_(ttl_ms) {}

	bool seenRecently(uint16_t src_addr, uint8_t seq_num, uint32_t now_ms);
	void record(uint16_t src_addr, uint8_t seq_num, uint32_t now_ms);
	void clear();

private:
	DedupEntry entries_[DEDUP_CACHE_CAPACITY] = {};
	uint32_t ttl_ms_;

	void purgeExpired(uint32_t now24);
};

class MeshNet {
public:
	explicit MeshNet(uint16_t node_addr);

	int addModule(PhysIface* iface);
	MeshPollStatus poll(uint32_t now_ms);
	bool announceNode();
	bool leaveNetwork();
	int sendData(const uint8_t* data, uint16_t len, uint16_t dst_addr, bool ack_req);
	uint16_t getAddress() const { return node_addr_; }
	uint8_t getIfaceCount() const { return ifaces_count_; }
	const uint8_t* readRcvData(uint16_t& out_len);

	FirstNeighborTable& firstNeighbors() { return first_neighbors_; }
	SecondNeighborTable& secondNeighbors() { return second_neighbors_; }

private:
	bool findRoute(uint16_t dst_addr, MeshRoute& route);
	bool routeUnicasts(uint32_t now_ms);
	void sendRREQ(uint16_t target_addr);
	MeshPollStatus processPendingTimeouts(uint32_t now_ms);
	void readFromIfaces();
	float calcQueueFactor(uint8_t used_slots, uint8_t capacity);
	uint8_t calcMetric(uint8_t current_metric, int8_t rssi, int8_t snr, bool is_transit);
	uint8_t processMetric(RingSlot* slot, uint8_t iface_idx);

	uint16_t node_addr_;
	uint8_t tx_seq_num_ = 0;
	PhysIface* ifaces_[MAX_MODULE_COUNT] = {};
	uint8_t ifaces_count_ = 0;

	CreateRingBuffer<TX_CAPACITY> tx_buffer_;
	CreateRingBuffer<RX_CAPACITY> rx_buffer_;
	CreateRingBuffer<ACK_CAPACITY> ack_buffer_;
	CreateSlottedBuffer<PENDING_RREP_CAPACITY> pending_buffer_;

	FirstNeighborTable first_neighbors_;
	SecondNeighborTable second_neighbors_;
	PendingRREPTable pending_rrep_table_;

	static constexpr uint16_t RCV_BUF_SIZE = static_cast<uint16_t>(RX_CAPACITY) * (MAX_PACKET_LEN + 1);
	uint8_t received_data_[RCV_BUF_SIZE] = {};
	uint16_t rcv_write_pos_ = 0;
	bool has_rcv_data_ = false;

	DedupCache ack_dedup_{ACK_DEDUP_TTL_MS};
	DedupCache bcast_dedup_;

	bool processRX(uint32_t now_ms);
	bool isFrameValid(const RingSlot& slot) const;
	void handleAckRequest(const MessageHeader* msg);
	void handleForwardMessage(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric);
	void handleRREQ(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric);
	void handleRREP(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric);
	void handleNodeAnnounce(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric);
	void handleNodeLeave(const MessageHeader* msg, const uint8_t* payload);
	void handleAckMessage(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric);
	void handleUserMessage(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric, uint32_t now_ms);
};

#endif
