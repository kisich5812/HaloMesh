#include <cstring>
#include "MeshNet.h"

MeshNet::MeshNet(uint16_t node_addr)
:	node_addr_(node_addr)
{}

int MeshNet::addModule(PhysIface* iface) {
	if (ifaces_count_ >= MAX_MODULE_COUNT) return MESHNET_NO_INTERFACE;

	ifaces_[ifaces_count_] = iface;
	ifaces_count_++;
	return ifaces_count_ - 1;
}

bool MeshNet::findRoute(uint16_t dst_addr, MeshRoute& route) {
	int first_idx = first_neighbors_.findBest(dst_addr);
	int second_idx = second_neighbors_.findBest(dst_addr);

	uint8_t first_metric = 0;
	uint8_t second_metric = 0;
	bool first_found = first_idx != ROUTING_NOT_FOUND;
	bool second_found = second_idx != ROUTING_NOT_FOUND;

	if (first_found) first_metric = first_neighbors_.get(first_idx).metric;
	if (second_found) second_metric = second_neighbors_.get(second_idx).metric;

	if (!first_found && !second_found) return false;

	if (first_found && (!second_found || first_metric >= second_metric)) {
		const NeighborEntry& entry = first_neighbors_.get(first_idx);
		route.next_hop_addr = entry.node_addr;
		route.iface_idx = entry.iface_idx;
		route.metric = entry.metric;
	}
	else {
		const RouteEntry& entry = second_neighbors_.get(second_idx);
		route.next_hop_addr = entry.next_hop_addr;
		route.iface_idx = entry.iface_idx;
		route.metric = entry.metric;
	}

	return true;
}

bool MeshNet::routeUnicasts(uint32_t now_ms) {
	uint8_t ack_count = ack_buffer_.getPackCount();
	for (uint8_t i = 0; i < ack_count; i++) {
		RingSlot ack_msg = ack_buffer_.read();
		if (ack_msg.len == 0) continue;

		MessageHeader* msg_header = reinterpret_cast<MessageHeader*>(ack_msg.packet);
		MeshRoute route;
		bool sent = false;
		if (findRoute(msg_header->dst_addr, route) && route.iface_idx < ifaces_count_) {
			PhysIface* iface = ifaces_[route.iface_idx];
			RingSlot slot = {};
			FrameHeader* frame_header = reinterpret_cast<FrameHeader*>(slot.packet);
			frame_header->tx_addr = node_addr_;
			frame_header->rx_addr = route.next_hop_addr;
			frame_header->msg_count = 1;
			frame_header->reserve = 0;

			uint16_t frame_len = sizeof(FrameHeader);
			if (iface->canAcceptPacket() && (frame_len + ack_msg.len <= MAX_PACKET_LEN)) {
				memcpy(slot.packet + frame_len, ack_msg.packet, ack_msg.len);
				slot.len = frame_len + ack_msg.len;
				slot.iface = route.iface_idx;

				if (iface->writePacket(&slot) == BUF_OK) {
					sent = true;
				}
			}
		}
		if (!sent) {
			ack_buffer_.write(&ack_msg);
		}
	}

	bool dispatched = false;

	while (true) {
		RingMetadata metadata[TX_CAPACITY];
		uint8_t metadata_count = tx_buffer_.getMetadata(metadata);
		if (metadata_count == 0) break;

		bool pass_dispatched = false;

		for (uint8_t i = 0; i < metadata_count; i++) {
			if (metadata[i].dst_addr == BROADCAST_ADDR) {
				RingSlot message = tx_buffer_.readIndex(metadata[i].index);
				if (message.len > 0) {
					RingSlot slot = {};
					FrameHeader* frame_header = reinterpret_cast<FrameHeader*>(slot.packet);
					frame_header->tx_addr = node_addr_;
					frame_header->rx_addr = BROADCAST_ADDR;
					frame_header->msg_count = 1;
					frame_header->reserve = 0;

					uint16_t frame_len = sizeof(FrameHeader);
					memcpy(slot.packet + frame_len, message.packet, message.len);
					slot.len = frame_len + message.len;

					for (uint8_t k = 0; k < ifaces_count_; k++) {
						if (ifaces_[k]->canAcceptPacket()) {
							slot.iface = k;
							ifaces_[k]->writePacket(&slot);
						}
					}
				}
				int8_t remove_idx[1] = { metadata[i].index };
				tx_buffer_.removeIndices(remove_idx, 1);
				dispatched = true;
				pass_dispatched = true;
				break;
			}

			MeshRoute selected_route;
			if (!findRoute(metadata[i].dst_addr, selected_route)) {
				RingSlot message = tx_buffer_.readIndex(metadata[i].index);
				if (message.len == 0) continue;

				bool already_searching = pending_buffer_.hasPendRREP(metadata[i].dst_addr);

				PendingSlot pend = {};
				static_cast<RingSlot&>(pend) = message;
				pend.send_time = now_ms & 0x00FFFFFFu;
				pend.retries = 0;
				pend.type = PEND_RREP;

				if (pending_buffer_.write(&pend) == BUF_OK) {
					int8_t remove_idx[1] = { metadata[i].index };
					tx_buffer_.removeIndices(remove_idx, 1);

					if (!already_searching) {
						sendRREQ(metadata[i].dst_addr);
					}

					pass_dispatched = true;
					break;
				}
				continue;
			}

			if (selected_route.iface_idx >= ifaces_count_) continue;
			PhysIface* iface = ifaces_[selected_route.iface_idx];
			if (!iface->canAcceptPacket()) continue;

			RingSlot slot = {};
			FrameHeader* frame_header = reinterpret_cast<FrameHeader*>(slot.packet);
			frame_header->tx_addr = node_addr_;
			frame_header->rx_addr = selected_route.next_hop_addr;
			frame_header->msg_count = 0;
			frame_header->reserve = 0;

			uint16_t frame_len = sizeof(FrameHeader);
			int8_t remove_indices[TX_CAPACITY];
			for (uint8_t idx = 0; idx < TX_CAPACITY; idx++) remove_indices[idx] = -1;
			uint8_t remove_count = 0;

			for (uint8_t j = 0; j < metadata_count; j++) {
				if (metadata[j].dst_addr == BROADCAST_ADDR) continue;

				MeshRoute candidate_route;
				if (!findRoute(metadata[j].dst_addr, candidate_route)) continue;
				if (candidate_route.iface_idx != selected_route.iface_idx ||
					candidate_route.next_hop_addr != selected_route.next_hop_addr) continue;

				RingSlot message = tx_buffer_.readIndex(metadata[j].index);
				if (message.len == 0) continue;
				if (frame_len + message.len > MAX_PACKET_LEN) continue;

				memcpy(slot.packet + frame_len, message.packet, message.len);
				frame_len += message.len;
				frame_header->msg_count++;
				remove_indices[remove_count++] = metadata[j].index;
			}

			if (remove_count == 0) continue;

			slot.len = frame_len;
			slot.iface = selected_route.iface_idx;

			if (iface->writePacket(&slot) == BUF_OK) {
				// Копируем наши USER_MSG с ACK_REQ в pending_buffer_ до удаления из tx_buffer_
				for (uint8_t r = 0; r < remove_count; r++) {
					RingSlot sent_msg = tx_buffer_.readIndex(remove_indices[r]);
					if (sent_msg.len < sizeof(MessageHeader)) continue;

					const MessageHeader* hdr = reinterpret_cast<const MessageHeader*>(sent_msg.packet);
					if (hdr->msg_type == USER_MSG && hdr->src_addr == node_addr_ && hdr->ACK_REQ) {
						if (!pending_buffer_.hasPendACK(hdr->dst_addr, hdr->seq_num)) {
							PendingSlot pend = {};
							static_cast<RingSlot&>(pend) = sent_msg;
							pend.send_time = now_ms & 0x00FFFFFFu;
							pend.retries = 0;
							pend.type = PEND_ACK;
							pending_buffer_.write(&pend);
						}
					}
				}

				tx_buffer_.removeIndices(remove_indices, remove_count);
				dispatched = true;
				pass_dispatched = true;
				break;
			}
		}

		if (!pass_dispatched) break;
	}

	return dispatched;
}

void MeshNet::sendRREQ(uint16_t target_addr) {
	if (target_addr == SERVICE_ADDR || target_addr == BROADCAST_ADDR || target_addr == node_addr_) return;

	RingSlot slot = {};
	MessageHeader* rreq = reinterpret_cast<MessageHeader*>(slot.packet);
	rreq->src_addr = node_addr_;
	rreq->dst_addr = BROADCAST_ADDR;
	rreq->TTL = DEFAULT_TTL;
	rreq->seq_num = tx_seq_num_++;
	rreq->data_len = sizeof(uint16_t);
	rreq->path_metric = static_cast<uint8_t>(static_cast<float>(PATH_METRIC_IDEAL) * calcQueueFactor(tx_buffer_.getPackCount(), TX_CAPACITY) + 0.5f);
	rreq->msg_type = RREQ_MSG;
	rreq->ACK_REQ = 0;
	rreq->reserve = 0;

	memcpy(slot.packet + sizeof(MessageHeader), &target_addr, sizeof(uint16_t));
	slot.len = static_cast<uint16_t>(sizeof(MessageHeader)) + sizeof(uint16_t);
	tx_buffer_.write(&slot);
}

MeshPollStatus MeshNet::processPendingTimeouts(uint32_t now_ms) {
	MeshPollStatus status = MESH_OK;

	// ACK
	while (true) {
		int idx = pending_buffer_.checkTimeout(now_ms, ACK_TIMEOUT_MS, PEND_ACK);
		if (idx == NO_TIMEOUT) break;

		PendingSlot slot = pending_buffer_.readIndex(idx);
		if (slot.len < sizeof(MessageHeader)) continue;

		if (slot.retries < MAX_ACK_RETRIES) {
			if (tx_buffer_.write(&slot) != BUF_OK) {
				// tx_buffer_ переполнен — возвращаем слот на место и пробуем на следующем такте
				pending_buffer_.write(&slot);
				break;
			}

			slot.retries++;
			slot.send_time = now_ms & 0x00FFFFFFu;
			pending_buffer_.write(&slot);
		}
		else {
			status = MESH_ERR_ACK_TIMEOUT;
		}
	}

	// RREP
	while (true) {
		int idx = pending_buffer_.checkTimeout(now_ms, RREP_TIMEOUT_MS, PEND_RREP);
		if (idx == NO_TIMEOUT) break;

		PendingSlot slot = pending_buffer_.readIndex(idx);
		if (slot.len < sizeof(MessageHeader)) continue;

		if (slot.retries < MAX_RREP_RETRIES) {
			const MessageHeader* hdr = reinterpret_cast<const MessageHeader*>(slot.packet);
			slot.retries++;
			slot.send_time = now_ms & 0x00FFFFFFu;
			pending_buffer_.write(&slot);
			sendRREQ(hdr->dst_addr);
		}
		else if (status == MESH_OK) status = MESH_ERR_NO_ROUTE;
	}

	return status;
}

int MeshNet::sendData(const uint8_t* data, uint16_t len, uint16_t dst_addr, bool ack_req) {
	if (data == nullptr || len == 0) return 0;

	uint16_t sent_len = 0;
	uint8_t start_metric = static_cast<uint8_t>(
		static_cast<float>(PATH_METRIC_IDEAL) * calcQueueFactor(tx_buffer_.getPackCount(), TX_CAPACITY) + 0.5f
	);

	while (sent_len < len) {
		uint16_t remaining = len - sent_len;
		uint8_t chunk_len = (remaining > MAX_MSG_DATA_LEN) ? MAX_MSG_DATA_LEN : static_cast<uint8_t>(remaining);

		RingSlot slot = {};
		
		MessageHeader* header = reinterpret_cast<MessageHeader*>(slot.packet);
		header->src_addr = node_addr_;
		header->dst_addr = dst_addr;
		header->TTL = DEFAULT_TTL;
		header->seq_num = tx_seq_num_++;
		header->data_len = chunk_len;
		header->path_metric = start_metric;
		header->msg_type = USER_MSG;
		header->ACK_REQ = ack_req ? 1 : 0;
		header->reserve = 0;

		memcpy(slot.packet + sizeof(MessageHeader), data + sent_len, chunk_len);
		slot.len = sizeof(MessageHeader) + chunk_len;
		slot.iface = 0;

		int result = tx_buffer_.write(&slot);
		if (result != BUF_OK) break;

		sent_len += chunk_len;
	}
	return sent_len;
}

void MeshNet::readFromIfaces() {
	for (uint8_t i = 0; i < ifaces_count_; i++) {
		if (rx_buffer_.bufferFull()) break;
		PhysIface* iface = ifaces_[i];
		if (iface == nullptr) continue;

		if (iface->hasPacket()) {
			RingSlot slot = {};
			int state = iface->readPacket(&slot);
			if (state == RADIOLIB_ERR_NONE && slot.len > 0) {
				float raw_rssi = iface->getRSSI();
				float raw_snr = iface->getSNR();

				if (raw_rssi > 127.0f) raw_rssi = 127.0f;
				if (raw_rssi < -128.0f) raw_rssi = -128.0f;
				if (raw_snr > 127.0f) raw_snr = 127.0f;
				if (raw_snr < -128.0f) raw_snr = -128.0f;

				slot.rssi = static_cast<int8_t>(raw_rssi >= 0.0f ? raw_rssi + 0.5f : raw_rssi - 0.5f);
				slot.snr = static_cast<int8_t>(raw_snr >= 0.0f ? raw_snr + 0.5f : raw_snr - 0.5f);
				slot.iface = i;

				rx_buffer_.write(&slot);
			}
		}
	}
}

float calcRssiFactor(int8_t rssi) {
	if (rssi >= -75) return 1.0f;
	if (rssi >= -105) return 1.0f - 0.4f * static_cast<float>(-75 - rssi) / 30.0f;
	if (rssi >= -120) return 0.6f - 0.4f * static_cast<float>(-105 - rssi) / 15.0f;
	return 0.1f;
}

float calcSnrFactor(int8_t snr) {
	if (snr >= 5) return 1.0f;
	if (snr >= -5) return 1.0f - 0.3f * static_cast<float>(5 - snr) / 10.0f;
	if (snr >= -15) return 0.7f - 0.45f * static_cast<float>(-5 - snr) / 10.0f;
	return 0.15f;
}

float MeshNet::calcQueueFactor(uint8_t used_slots, uint8_t capacity) {
	if (capacity == 0 || used_slots == 0) return 1.0f;
	float ratio = static_cast<float>(used_slots) / static_cast<float>(capacity);
	if (ratio <= 0.25f) return 1.0f;
	float factor = 1.0f - 0.65f * ((ratio - 0.25f) / 0.75f);
	return factor < 0.35f ? 0.35f : factor;
}

uint8_t MeshNet::calcMetric(uint8_t current_metric, int8_t rssi, int8_t snr, bool is_transit) {
	float m = static_cast<float>(current_metric);
	m *= calcRssiFactor(rssi);
	m *= calcSnrFactor(snr);
	if (is_transit) m *= calcQueueFactor(tx_buffer_.getPackCount(), TX_CAPACITY);

	if (m < 1.0f && current_metric > 0) m = 1.0f;
	if (m > PATH_METRIC_IDEAL) m = PATH_METRIC_IDEAL;
	return static_cast<uint8_t>(m + 0.5f);
}

uint8_t smoothMetric(uint8_t old_metric, uint8_t new_metric) {
	return static_cast<uint8_t>((static_cast<uint16_t>(old_metric) + static_cast<uint16_t>(new_metric) + 1) / 2);
}

uint8_t MeshNet::processMetric(RingSlot* slot, uint8_t iface_idx) {
	if (slot == nullptr || slot->len < sizeof(FrameHeader)) return 0;

	const FrameHeader* frame = reinterpret_cast<const FrameHeader*>(slot->packet);
	uint16_t prev_hop = frame->tx_addr;

	uint8_t direct_metric = calcMetric(PATH_METRIC_IDEAL, slot->rssi, slot->snr, false);
	if (prev_hop != node_addr_ && prev_hop != BROADCAST_ADDR && prev_hop != SERVICE_ADDR) {
		NeighborEntry neighbor(prev_hop, direct_metric, iface_idx);
		int existing_idx = first_neighbors_.find(neighbor);
		if (existing_idx != ROUTING_NOT_FOUND) {
			uint8_t old_metric = first_neighbors_.get(existing_idx).metric;
			neighbor.metric = smoothMetric(old_metric, direct_metric);
		}
		first_neighbors_.write(neighbor);
	}

	uint8_t resulting_metric = direct_metric;
	uint16_t offset = sizeof(FrameHeader);

	for (uint8_t m = 0; m < frame->msg_count; m++) {
		if (offset + sizeof(MessageHeader) > slot->len) break;

		const MessageHeader* msg = reinterpret_cast<const MessageHeader*>(slot->packet + offset);
		uint16_t msg_total_len = sizeof(MessageHeader) + msg->data_len;
		if (offset + msg_total_len > slot->len) break;

		bool is_transit = (msg->dst_addr != node_addr_) && (msg->dst_addr != BROADCAST_ADDR);
		uint8_t base_metric = (msg->path_metric > 0) ? msg->path_metric : PATH_METRIC_IDEAL;
		resulting_metric = calcMetric(base_metric, slot->rssi, slot->snr, is_transit);

		if (msg->src_addr != node_addr_ &&
			msg->src_addr != prev_hop &&
			msg->src_addr != BROADCAST_ADDR &&
			msg->src_addr != SERVICE_ADDR) {
			RouteEntry route(msg->src_addr, resulting_metric, prev_hop, iface_idx);
			int existing_idx = second_neighbors_.find(route);
			if (existing_idx != ROUTING_NOT_FOUND) {
				uint8_t old_metric = second_neighbors_.get(existing_idx).metric;
				route.metric = smoothMetric(old_metric, resulting_metric);
			}
			second_neighbors_.write(route);
		}

		offset += msg_total_len;
	}

	return resulting_metric;
}

bool MeshNet::isFrameValid(const RingSlot& slot) const {
	if (slot.len < sizeof(FrameHeader)) return false;

	const FrameHeader* frame = reinterpret_cast<const FrameHeader*>(slot.packet);
	if (frame->msg_count == 0) return false;

	uint16_t offset = sizeof(FrameHeader);
	for (uint8_t m = 0; m < frame->msg_count; m++) {
		if (static_cast<uint32_t>(offset) + sizeof(MessageHeader) > slot.len) {
			return false;
		}

		const MessageHeader* msg = reinterpret_cast<const MessageHeader*>(slot.packet + offset);
		uint32_t msg_total_len = static_cast<uint32_t>(sizeof(MessageHeader)) + msg->data_len;
		if (static_cast<uint32_t>(offset) + msg_total_len > slot.len) {
			return false;
		}

		offset = static_cast<uint16_t>(offset + msg_total_len);
	}

	return true;
}

bool MeshNet::processRX(uint32_t now_ms) {
	readFromIfaces();
	if (rcv_write_pos_ > 0 || has_rcv_data_) {
		for (uint16_t i = 0; i < rcv_write_pos_; i++) {
			received_data_[i] = 0;
		}
		received_data_[0] = 0;
		rcv_write_pos_ = 0;
		has_rcv_data_ = false;
	}

	received_data_[0] = 0;
	rcv_write_pos_ = 1;

	uint8_t available = static_cast<uint8_t>(rx_buffer_.getPackCount());
	for (uint8_t i = 0; i < available; i++) {
		RingSlot slot = rx_buffer_.read();
		if (!isFrameValid(slot)) continue;

		const FrameHeader* frame = reinterpret_cast<const FrameHeader*>(slot.packet);
		uint8_t updated_metric = processMetric(&slot, slot.iface);

		uint16_t offset = sizeof(FrameHeader);
		for (uint8_t m = 0; m < frame->msg_count; m++) {
			const MessageHeader* msg = reinterpret_cast<const MessageHeader*>(slot.packet + offset);
			const uint8_t* payload = slot.packet + offset + sizeof(MessageHeader);
			offset = static_cast<uint16_t>(offset + sizeof(MessageHeader) + msg->data_len);

			if (msg->dst_addr == BROADCAST_ADDR) {
				if (bcast_dedup_.seenRecently(msg->src_addr, msg->seq_num, now_ms)) continue;
				bcast_dedup_.record(msg->src_addr, msg->seq_num, now_ms);
			}

			switch (msg->msg_type) {
				case USER_MSG:
					handleUserMessage(msg, payload, updated_metric, now_ms);
					break;

				case ACK_MSG:
					handleAckMessage(msg, payload, updated_metric);
					break;

				case RREQ_MSG:
					handleRREQ(msg, payload, updated_metric);
					break;

				case RREP_MSG:
					handleRREP(msg, payload, updated_metric);
					break;

				case NODE_ANNOUNCE_MSG:
					handleNodeAnnounce(msg, payload, updated_metric);
					break;

				case NODE_LEAVE_MSG:
					handleNodeLeave(msg, payload);
					break;

				default:
					break;
			}
		}
	}
	return has_rcv_data_;
}

void MeshNet::handleUserMessage(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric, uint32_t now_ms) {
	if (msg == nullptr) return;

	bool is_broadcast = (msg->dst_addr == BROADCAST_ADDR);
	bool is_for_me = (msg->dst_addr == node_addr_) || is_broadcast;

	if (is_for_me) {
		if (!is_broadcast && msg->ACK_REQ) {
			if (ack_dedup_.seenRecently(msg->src_addr, msg->seq_num, now_ms)) {
				handleAckRequest(msg);
				return;
			}
			ack_dedup_.record(msg->src_addr, msg->seq_num, now_ms);
		}

		uint32_t needed = sizeof(msg->src_addr) + 1u + msg->data_len;
		if ((static_cast<uint32_t>(rcv_write_pos_) + needed) <= RCV_BUF_SIZE && received_data_[0] < 255u) {
			memcpy(received_data_ + rcv_write_pos_, &msg->src_addr, sizeof(msg->src_addr));
			rcv_write_pos_ += sizeof(msg->src_addr);
			received_data_[rcv_write_pos_++] = msg->data_len;

			if (msg->data_len > 0) {
				memcpy(received_data_ + rcv_write_pos_, payload, msg->data_len);
				rcv_write_pos_ += msg->data_len;
			}
			received_data_[0]++;
			has_rcv_data_ = true;
		}

		if (!is_broadcast && msg->ACK_REQ) {
			handleAckRequest(msg);
		}
	}

	if (((msg->dst_addr != node_addr_) || is_broadcast) && msg->TTL > 1) {
		handleForwardMessage(msg, payload, updated_metric);
	}
}

void MeshNet::handleAckMessage(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric) {
	if (msg == nullptr) return;

	if (msg->dst_addr == node_addr_) pending_buffer_.confirmACK(msg->src_addr, msg->seq_num);
	else if (msg->TTL > 1) handleForwardMessage(msg, payload, updated_metric);
}

void MeshNet::handleNodeAnnounce(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric) {
	if (msg == nullptr || msg->src_addr == node_addr_ || msg->src_addr == SERVICE_ADDR) return;

	if (msg->TTL > 1) {
		handleForwardMessage(msg, payload, updated_metric);
	}
}

void MeshNet::handleAckRequest(const MessageHeader* msg) {
	if (msg == nullptr || msg->src_addr == SERVICE_ADDR || msg->src_addr == BROADCAST_ADDR) return;

	RingSlot slot = {};
	MessageHeader* ack = reinterpret_cast<MessageHeader*>(slot.packet);
	ack->src_addr = node_addr_;
	ack->dst_addr = msg->src_addr;
	ack->TTL = DEFAULT_TTL;
	ack->seq_num = msg->seq_num;
	ack->data_len = 0;
	ack->path_metric = static_cast<uint8_t>(static_cast<float>(PATH_METRIC_IDEAL) * calcQueueFactor(tx_buffer_.getPackCount(), TX_CAPACITY) + 0.5f);
	ack->msg_type = ACK_MSG;
	ack->ACK_REQ = 0;
	ack->reserve = 0;

	slot.len = sizeof(MessageHeader);
	ack_buffer_.write(&slot);
}

void MeshNet::handleForwardMessage(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric) {
	if (msg == nullptr || msg->TTL <= 1) return;
	if (msg->data_len > MAX_MSG_DATA_LEN) return;
	if (msg->data_len > 0 && payload == nullptr) return;

	RingSlot slot = {};
	MessageHeader* fwd = reinterpret_cast<MessageHeader*>(slot.packet);
	*fwd = *msg;
	fwd->TTL = static_cast<uint8_t>(msg->TTL - 1);
	fwd->path_metric = updated_metric;

	if (msg->data_len > 0) {
		std::memcpy(slot.packet + sizeof(MessageHeader), payload, msg->data_len);
	}

	slot.len = static_cast<uint16_t>(sizeof(MessageHeader)) + msg->data_len;
	tx_buffer_.write(&slot);
}

void MeshNet::handleRREQ(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric) {
	if (msg == nullptr || payload == nullptr || msg->data_len < sizeof(uint16_t)) return;
	if (msg->src_addr == node_addr_ || msg->src_addr == SERVICE_ADDR) return;

	uint16_t target_addr = SERVICE_ADDR;
	std::memcpy(&target_addr, payload, sizeof(uint16_t));
	if (target_addr == SERVICE_ADDR || target_addr == BROADCAST_ADDR) return;

	bool can_reply = false;
	uint8_t reply_metric = PATH_METRIC_IDEAL;

	if (target_addr == node_addr_) {
		can_reply = true;
		reply_metric = PATH_METRIC_IDEAL;
	}
	else {
		MeshRoute known_route;
		if (findRoute(target_addr, known_route)) {
			can_reply = true;
			reply_metric = known_route.metric;
		}
	}

	if (can_reply) {
		float m = static_cast<float>(reply_metric) * calcQueueFactor(tx_buffer_.getPackCount(), TX_CAPACITY);
		if (m < 1.0f && reply_metric > 0) m = 1.0f;
		RingSlot slot = {};
		MessageHeader* rrep = reinterpret_cast<MessageHeader*>(slot.packet);
		rrep->src_addr = node_addr_;
		rrep->dst_addr = msg->src_addr;
		rrep->TTL = DEFAULT_TTL;
		rrep->seq_num = tx_seq_num_++;
		rrep->data_len = sizeof(uint16_t);
		rrep->path_metric = static_cast<uint8_t>(m + 0.5f);
		rrep->msg_type = RREP_MSG;
		rrep->ACK_REQ = 0;
		rrep->reserve = 0;

		std::memcpy(slot.packet + sizeof(MessageHeader), &target_addr, sizeof(uint16_t));
		slot.len = static_cast<uint16_t>(sizeof(MessageHeader)) + sizeof(uint16_t);
		tx_buffer_.write(&slot);
	}
	else if (msg->TTL > 1) {
		handleForwardMessage(msg, payload, updated_metric);
	}
}

void MeshNet::handleRREP(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric) {
	if (msg == nullptr || payload == nullptr || msg->data_len < sizeof(uint16_t)) return;

	uint16_t target_addr = SERVICE_ADDR;
	std::memcpy(&target_addr, payload, sizeof(uint16_t));
	if (target_addr == SERVICE_ADDR || target_addr == BROADCAST_ADDR) return;

	// Если ответил промежуточный узел (а не сам target_addr), записываем маршрут к target_addr
	if (target_addr != node_addr_ && first_neighbors_.findByAddr(target_addr) == ROUTING_NOT_FOUND) {
		MeshRoute via_route;
		if (findRoute(msg->src_addr, via_route)) {
			RouteEntry entry(target_addr, updated_metric, via_route.next_hop_addr, via_route.iface_idx);
			if (second_neighbors_.write(entry) == ROUTING_FULL) {
				pending_rrep_table_.write(entry);
			}
		}
	}

	if (msg->dst_addr == node_addr_) {
		// Мы инициатор поиска: переносим все отложенные пакеты к target_addr в tx_buffer_
		while (true) {
			PendingSlot pend = pending_buffer_.readPendPack(target_addr);
			if (pend.len == 0) break;

			if (tx_buffer_.write(&pend) != BUF_OK) {
				pending_buffer_.write(&pend);
				break;
			}
		}
	}
	else if (msg->TTL > 1) {
		handleForwardMessage(msg, payload, updated_metric);
	}
}

void MeshNet::handleNodeLeave(const MessageHeader* msg, const uint8_t* payload) {
	if (msg == nullptr || msg->src_addr == node_addr_ || msg->src_addr == SERVICE_ADDR) return;

	first_neighbors_.removeByAddr(msg->src_addr);
	second_neighbors_.removeByAddr(msg->src_addr);
	second_neighbors_.removeByNeighbor(msg->src_addr);
	pending_rrep_table_.removeByAddr(msg->src_addr);
	pending_rrep_table_.removeByNeighbor(msg->src_addr);

	if (msg->TTL > 1) {
		handleForwardMessage(msg, payload, msg->path_metric);
	}
}

const uint8_t* MeshNet::readRcvData(uint16_t& out_len) {
	if (!has_rcv_data_ || rcv_write_pos_ <= 1) {
		out_len = 0;
		return nullptr;
	}

	static uint8_t out_buf[RCV_BUF_SIZE] = {};
	out_len = rcv_write_pos_;
	for (uint16_t i = 0; i < out_len; i++) {
		out_buf[i] = received_data_[i];
		received_data_[i] = 0;
	}

	rcv_write_pos_ = 0;
	has_rcv_data_ = false;
	return out_buf;
}

// Cache

void DedupCache::purgeExpired(uint32_t now24) {
	for (uint16_t i = 0; i < DEDUP_CACHE_CAPACITY; i++) {
		if (entries_[i].src_addr == SERVICE_ADDR) continue;

		uint32_t age = (now24 - entries_[i].timestamp) & 0x00FFFFFFu;
		if (age > ttl_ms_) {
			entries_[i].src_addr = SERVICE_ADDR;
			entries_[i].seq_num = 0;
			entries_[i].timestamp = 0;
			entries_[i].reserved = 0;
		}
	}
}

bool DedupCache::seenRecently(uint16_t src_addr, uint8_t seq_num, uint32_t now_ms) {
	if (src_addr == SERVICE_ADDR) return false;

	uint32_t now24 = now_ms & 0x00FFFFFFu;
	purgeExpired(now24);

	for (uint16_t i = 0; i < DEDUP_CACHE_CAPACITY; i++) {
		if (entries_[i].src_addr == src_addr && entries_[i].seq_num == seq_num) {
			return true;
		}
	}
	return false;
}

void DedupCache::record(uint16_t src_addr, uint8_t seq_num, uint32_t now_ms) {
	if (src_addr == SERVICE_ADDR) return;
	uint32_t now24 = now_ms & 0x00FFFFFFu;
	purgeExpired(now24);

	int free_idx = -1;
	uint32_t oldest_age = 0;
	int oldest_idx = 0;
	for (uint16_t i = 0; i < DEDUP_CACHE_CAPACITY; i++) {
		if (entries_[i].src_addr == SERVICE_ADDR) {
			free_idx = static_cast<int>(i);
			break;
		}

		if (entries_[i].src_addr == src_addr && entries_[i].seq_num == seq_num) {
			entries_[i].seq_num = seq_num;
			entries_[i].timestamp = now24;
			return;
		}

		uint32_t age = (now24 - entries_[i].timestamp) & 0x00FFFFFFu;
		if (age >= oldest_age) {
			oldest_age = age;
			oldest_idx = static_cast<int>(i);
		}
	}

	int target = (free_idx >= 0) ? free_idx : oldest_idx;
	entries_[target].src_addr = src_addr;
	entries_[target].seq_num = seq_num;
	entries_[target].timestamp = now24;
	entries_[target].reserved = 0;
}

void DedupCache::clear() {
	for (uint16_t i = 0; i < DEDUP_CACHE_CAPACITY; i++) {
		entries_[i].src_addr = SERVICE_ADDR;
		entries_[i].seq_num = 0;
		entries_[i].timestamp = 0;
		entries_[i].reserved = 0;
	}
}

bool MeshNet::announceNode() {
	RingSlot slot = {};
	MessageHeader* header = reinterpret_cast<MessageHeader*>(slot.packet);
	header->src_addr = node_addr_;
	header->dst_addr = BROADCAST_ADDR;
	header->TTL = DEFAULT_TTL;
	header->seq_num = tx_seq_num_++;
	header->data_len = 0;
	header->path_metric = PATH_METRIC_IDEAL;
	header->msg_type = NODE_ANNOUNCE_MSG;
	header->ACK_REQ = 0;
	header->reserve = 0;

	slot.len = sizeof(MessageHeader);
	return tx_buffer_.write(&slot) == BUF_OK;
}

bool MeshNet::leaveNetwork() {
	RingSlot slot = {};
	MessageHeader* header = reinterpret_cast<MessageHeader*>(slot.packet);
	header->src_addr = node_addr_;
	header->dst_addr = BROADCAST_ADDR;
	header->TTL = DEFAULT_TTL;
	header->seq_num = tx_seq_num_++;
	header->data_len = 0;
	header->path_metric = PATH_METRIC_IDEAL;
	header->msg_type = NODE_LEAVE_MSG;
	header->ACK_REQ = 0;
	header->reserve = 0;

	slot.len = sizeof(MessageHeader);
	return tx_buffer_.write(&slot) == BUF_OK;
}

MeshPollStatus MeshNet::poll(uint32_t now_ms) {
	for (uint8_t i = 0; i < ifaces_count_; i++) {
		if (ifaces_[i] != nullptr) ifaces_[i]->checkDoneTX();
	}
	bool has_data = processRX(now_ms);
	MeshPollStatus status = processPendingTimeouts(now_ms);
	routeUnicasts(now_ms);
	for (uint8_t i = 0; i < ifaces_count_; i++) {
		if (ifaces_[i] != nullptr) ifaces_[i]->poll();
	}
	if (has_data) return MESH_RECEIVED_DATA;
	return status;
}
