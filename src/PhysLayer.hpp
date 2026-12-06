#ifndef PHYSLAYER_HPP
#define PHYSLAYER_HPP

#include "Buffer.h"
#include "PhysLayer.h"
#include <cstdint>

template <typename ModuleType>
PhysLayer<ModuleType>::PhysLayer(ModuleType* module, int dio_pin, int cs_pin, int SF, float freq, int tx_power,
		int preamble_len, float bandwidth, int coding_rate, int amp_lim, float TXCO_volt, bool use_LDO)
:	module_(module),
	dio_pin_(dio_pin),
	cs_pin_(cs_pin),
	SF_(SF),
	freq_(freq),
	tx_power_(tx_power),
	preamble_len_(preamble_len),
	bandwidth_(bandwidth),
	coding_rate_(coding_rate),
	amp_lim_(amp_lim),
	TXCO_volt_(TXCO_volt),
	use_LDO_(use_LDO),
	state_(PHY_IDLE)
{};

// initialize module and set it
template <typename ModuleType>
int PhysLayer<ModuleType>::begin() {
	if (modules_count_ >= MAX_MODULE_COUNT) return RADIOLIB_ERR_UNKNOWN;
	if (dio_pin_ < 0) return RADIOLIB_ERR_UNKNOWN;
	for (int idx = 0; idx < modules_count_; idx++)
		if (modules_[idx].pin == dio_pin_ && modules_[idx].mod_ptr != nullptr) return RADIOLIB_ERR_UNKNOWN;
	
	int state = module_->begin(freq_, bandwidth_, SF_, coding_rate_, 0x08, tx_power_, amp_lim_, preamble_len_, TXCO_volt_, use_LDO_);
	if (state != RADIOLIB_ERR_NONE) return state;
	
	modules_[modules_count_].pin = dio_pin_;
	modules_[modules_count_].mod_ptr = static_cast<PhysIface*>(this);
	modules_count_++;
	
	module_->setDio1Action(PhysIface::modulesIntr);
	state_ = RX_ACTIVE;	
	state = module_->startReceive();	// start listening broadcast
	if (state != RADIOLIB_ERR_NONE) {
		modules_count_--;
		modules_[modules_count_].pin = 0;
		modules_[modules_count_].mod_ptr = nullptr;
		state_ = PHY_IDLE;
		return state;
	}
	return RADIOLIB_ERR_NONE;
}

template <typename ModuleType>
int PhysLayer<ModuleType>::setSyncWord(uint8_t word) {
	return module_->setSyncWord(word);
}

template <typename ModuleType>
void PhysLayer<ModuleType>::moduleINT(void) {
	switch (state_) {
		case RX_ACTIVE:
			state_ = RX_DONE;
			break;

		case TX_ACTIVE:
			state_ = TX_DONE;
			break;

		default:
			break;
	}
}

template <typename ModuleType>
int PhysLayer<ModuleType>::checkDoneTX() {
	if (state_ == TX_DONE) {
		int state = module_->finishTransmit();
		if (state != RADIOLIB_ERR_NONE) {
			state_ = PHY_ERROR;
			return state;
		}

		state_ = RX_ACTIVE;
		state = module_->startReceive();
		if (state != RADIOLIB_ERR_NONE) {
			state_ = PHY_ERROR;
			return state;
		}
	}

	return RADIOLIB_ERR_NONE;
}

template <typename ModuleType>
int PhysLayer<ModuleType>::writePacket(RingSlot* packet) {
	if (packet == nullptr) return RADIOLIB_ERR_INVALID_ARG;
	return module_tx_buffer_.write(packet);
}

template <typename ModuleType>
int PhysLayer<ModuleType>::readPacket(RingSlot* packet) {
	if (state_ != RX_DONE) return RADIOLIB_ERR_INVALID_STATE;
	packet->len = module_->getPacketLength();
	int read_state = module_->readData(packet->packet, packet->len);

	state_ = RX_ACTIVE;
	int rx_state = module_->startReceive();
	if (rx_state != RADIOLIB_ERR_NONE) {
		state_ = PHY_ERROR;
		return rx_state;
	}
	return read_state;
}

template <typename ModuleType>
void PhysLayer<ModuleType>::poll() {
	if (state_ == RX_ACTIVE) {
		if (module_tx_buffer_.getPackCount() > 0) {
			RingSlot slot = module_tx_buffer_.read();
			if (slot.len > 0) {
				state_ = TX_ACTIVE;
				int state = module_->startTransmit(slot.packet, slot.len);
				if (state != RADIOLIB_ERR_NONE) {
					state_ = RX_ACTIVE;
					int rx_state = module_->startReceive();
					if (rx_state != RADIOLIB_ERR_NONE) {
						state_ = PHY_ERROR;
					}
				}
			}
		}
	}
}

#endif
