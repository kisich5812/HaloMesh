#include <cstdint>
#include "Buffer.h"
#include "Header.h"

// ---------- Ring Buffer realisation -----------
RingBuffer::RingBuffer(RingSlot* storage, int capacity)
:	buffer_(storage),
	capacity_(capacity)
{}

RingSlot RingBuffer::read() {
	RingSlot packet;
	if (head_ != tail_) {
		packet = buffer_[tail_];
		buffer_[tail_] = {};
		tail_ = (tail_ + 1) % capacity_;
	} else if (buffer_[head_].len > 0) {
		packet = buffer_[tail_];
		buffer_[tail_] = {};
	}
	return packet;
}

RingSlot RingBuffer::readIndex(uint8_t index) {
	if (index >= capacity_) return {};
	return buffer_[index];
}

uint8_t RingBuffer::getMetadata(RingMetadata* metadata) {
	int pack_count = getPackCount();

	for (int i = 0; i < pack_count; i++) {
		int index = (tail_ + i) % capacity_;
		MessageHeader* header = reinterpret_cast<MessageHeader*>(buffer_[index].packet);

		metadata[i].dst_addr = header->dst_addr;
		metadata[i].data_len = header->data_len;
		metadata[i].index = static_cast<uint8_t>(index);
	}

	return pack_count;
}

int RingBuffer::removeIndices(const int8_t* indices, uint8_t count) {
	int pack_count = getPackCount();
	int kept_count = 0;
	int empty_index = tail_;
	bool empty_found = false;

	for (uint8_t i = 0; i < count; i++) {
		if (indices[i] != -1) buffer_[indices[i]] = {};
	}

	for (int i = 0; i < pack_count; i++) {
		int read_index = (tail_ + i) % capacity_;

		if (buffer_[read_index].len == 0) {
			if (!empty_found) {
				empty_index = read_index;
				empty_found = true;
			}
		}
		else if (empty_found) {
			buffer_[empty_index] = buffer_[read_index];
			buffer_[read_index] = {};

			empty_index = (empty_index + 1) % capacity_;
			kept_count++;
		}
		else {
			kept_count++;
		}
	}

	head_ = (kept_count > 0) ? (tail_ + kept_count - 1) % capacity_ : tail_;
	return BUF_OK;
}

int RingBuffer::write(RingSlot* packet) {
	if (packet == nullptr) return NULL_PTR_ERR;
	if ((head_ + 1) % capacity_ == tail_ && buffer_[head_].len != 0) return BUFFER_OVERFLOW;
	if (buffer_[head_].len != 0) head_ = (head_ + 1) % capacity_;
	buffer_[head_] = *packet;
	return BUF_OK;
}

// --------- Slotted Buffer realisation -----------
SlottedBuffer::SlottedBuffer(PendingSlot* storage, int capacity)
:	buffer_(storage),
	capacity_(capacity)
{}

int SlottedBuffer::write(PendingSlot* packet) {
	for (int idx = 0; idx < capacity_; idx++) {
		if (buffer_[idx].len == 0) {
			buffer_[idx] = *packet;
			return BUF_OK;
		}
	}
	return BUFFER_OVERFLOW;
}

int SlottedBuffer::confirmACK(uint16_t addr, uint8_t seq_num) {
	for (int idx = 0; idx < capacity_; idx++) {
		if (buffer_[idx].len < sizeof(MessageHeader)) continue;
		MessageHeader* header = reinterpret_cast<MessageHeader*>(buffer_[idx].packet);
		if (header->dst_addr == addr && header->seq_num == seq_num && buffer_[idx].type == PEND_ACK) {
			buffer_[idx] = {};
			return BUF_OK;
		}
	}
	return ERR_NO_PACK;
}

PendingSlot SlottedBuffer::readPendPack(uint16_t dst_addr) {
	PendingSlot slot = {};
	for (int idx = 0; idx < capacity_; idx++) {
		if (buffer_[idx].len < sizeof(MessageHeader)) continue;
		MessageHeader* header = reinterpret_cast<MessageHeader*>(buffer_[idx].packet);
		if (header->dst_addr == dst_addr && buffer_[idx].type == PEND_RREP) {
			slot = buffer_[idx];
			buffer_[idx] = {};
			return slot;
		}
	}
	return slot;
}

PendingSlot SlottedBuffer::read() {
	PendingSlot slot = {};
	for (int idx = 0; idx < capacity_; idx++) {
		if (buffer_[idx].len > 0) {
			slot = buffer_[idx];
			buffer_[idx] = {};
			return slot;
		}
	}
	return slot;
}

PendingSlot SlottedBuffer::readIndex(int index) {
	PendingSlot slot = {};
	if ((0 > index) || (index >= capacity_)) return slot;
	slot = buffer_[index];
	buffer_[index] = {};
	return slot;
}

int SlottedBuffer::checkTimeout(uint32_t now, uint32_t time, PendingType type) {
	now = now & 0x00FFFFFF;
	for (int idx = 0; idx < capacity_; idx++) {
		if (buffer_[idx].len > 0 && buffer_[idx].type == type &&
			(((now - buffer_[idx].send_time) & 0x00FFFFFF) > time)) {
			return idx;
		}
	}
	return NO_TIMEOUT;
}

bool SlottedBuffer::hasPendACK(uint16_t dst_addr, uint8_t seq_num) const {
	for (int idx = 0; idx < capacity_; idx++) {
		if (buffer_[idx].len < sizeof(MessageHeader)) continue;
		const MessageHeader* header = reinterpret_cast<const MessageHeader*>(buffer_[idx].packet);
		if (header->dst_addr == dst_addr && header->seq_num == seq_num && buffer_[idx].type == PEND_ACK) {
			return true;
		}
	}
	return false;
}

bool SlottedBuffer::hasPendRREP(uint16_t dst_addr) const {
	for (int idx = 0; idx < capacity_; idx++) {
		if (buffer_[idx].len < sizeof(MessageHeader)) continue;
		const MessageHeader* header = reinterpret_cast<const MessageHeader*>(buffer_[idx].packet);
		if (header->dst_addr == dst_addr && buffer_[idx].type == PEND_RREP) {
			return true;
		}
	}
	return false;
}
