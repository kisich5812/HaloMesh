#ifndef BUFFER_H
#define BUFFER_H

#include <cstdint>
#include "Header.h"

// ------- Buffers operations states -------
enum BufferStates {
	BUF_OK = 0,
	BUFFER_OVERFLOW = -1,
	NULL_PTR_ERR = -2,
	ERR_NO_PACK = -3,
	NO_TIMEOUT = -4
};

// -------- Buffers slots structure --------
struct alignas(4) RingSlot {		// struct of one slot of buffer
	uint8_t packet[256] = {0};
	uint16_t len = 0;
	int8_t rssi = 0;
	int8_t snr = 0;
	uint8_t iface = 0;
};

struct RingMetadata {
	uint16_t dst_addr;
	uint8_t data_len;
	int8_t index;
};

struct PendingSlot : public RingSlot {
	uint32_t send_time : 24;
	uint32_t retries   : 7;
	uint32_t type	   : 1;	// 0 - pending ACK 1 - pending RREP
};

enum PendingType {
	PEND_ACK = 0,
	PEND_RREP = 1
};

// -------------- Ring Buffer --------------
class RingBuffer {
	public:
		RingBuffer(RingSlot* storage, int capacity);
		RingSlot read();						// read packet from buffer
		RingSlot readIndex(uint8_t index);				// read packet by physical storage index without removing it
		uint8_t getMetadata(RingMetadata* metadata);			// fill metadata for all packets and return packet count
		int removeIndices(const int8_t* indices, uint8_t count);	// remove selected packets and compact buffer
		int write(RingSlot* packet);				// write packet to buffer
		int getPackCount() const {				// get count of packets in buffer
			if (buffer_[head_].len == 0) return 0;
			return (capacity_ + head_ - tail_) % capacity_ + 1;
		}
		bool bufferFull() const { return getPackCount() == capacity_; }
	
	private:
		int head_ = 0;
		int tail_ = 0;
		int capacity_;
		RingSlot* buffer_;
};

template <int capacity>
class CreateRingBuffer : public RingBuffer {
	private:
		RingSlot storage_[capacity];

	public:
		CreateRingBuffer() : RingBuffer(storage_, capacity) {}
};

// ----------- Slotted Buffer --------------
class SlottedBuffer {
	public:
		SlottedBuffer(PendingSlot* storage, int capacity);

		int write(PendingSlot* packet);				// write packet pending for ACK or RREP
		int confirmACK(uint16_t addr, uint8_t seq_num);		// delete packet from buffer after ACK
		PendingSlot readPendPack(uint16_t dst_addr);		// read first packet that pending to transmit
		
		PendingSlot read();					// read first ain't empty packet
		PendingSlot readIndex(int index);			// read packet over index
		int checkTimeout(uint32_t now, uint32_t time = 3000, PendingType type = PEND_ACK);	// return index of first timed out packet pending ACK
		bool hasPendACK(uint16_t dst_addr, uint8_t seq_num) const;
		bool hasPendRREP(uint16_t dst_addr) const;

	private:
		int capacity_;
		PendingSlot* buffer_;
};

template <int capacity>
class CreateSlottedBuffer : public SlottedBuffer {
	private:
		PendingSlot storage_[capacity];
	
	public:
		CreateSlottedBuffer() : SlottedBuffer(storage_, capacity) {}
};

#endif
