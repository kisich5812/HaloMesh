#ifndef PHYSLAYER
#define PHYSLAYER

#include <RadioLib.h>
#include <cstdint>
#include "Buffer.h"

#define MAX_MODULE_COUNT 64

enum RadioState : uint8_t {
	PHY_IDLE = 0,	// модуль ещё не запущен или неактивен
	RX_ACTIVE,	// модуль принимает пакеты
	RX_DONE,	// пакет принят, ожидает чтения
	TX_ACTIVE,	// модуль передаёт пакет
	TX_DONE,	// передача завершена, ожидается обработка
	PHY_ERROR	// ошибка модуля
};

class PhysIface {
	public:
		virtual ~PhysIface() = default;
		// modules functions
		virtual int begin() = 0;
		virtual int writePacket(RingSlot* packet) = 0;
		virtual int readPacket(RingSlot* packet) = 0;
		virtual int setSyncWord(uint8_t word) = 0;
		virtual int getSF() const = 0;
		virtual float getfreq() const = 0;
		virtual bool hasPacket() const = 0;
		virtual int checkDoneTX() = 0;
		virtual void moduleINT(void) = 0;
		virtual float getRSSI() = 0;
		virtual float getSNR() = 0;
		virtual bool canAcceptPacket() const = 0;
		virtual void poll() = 0;
		
		// Structure for module's errors
		struct ModuleError {
			int error;
			PhysIface* module;
		};

		// Iface functions
		static void modulesIntr(void);
		static ModuleError processDoneTX();

	protected:
		struct RegModule {
			PhysIface* mod_ptr;
			int pin;
		};
		static int modules_count_;
		static RegModule modules_[MAX_MODULE_COUNT];
};

template <typename ModuleType>
class PhysLayer : public PhysIface {
	public:
		PhysLayer(ModuleType* module, int dio_pin, int cs_pin, int SF = 8, float freq = 868.0f, int tx_power = 10,
				int preamble_len = 8, float bandwidth = 125.0f, int coding_rate = 5, int amp_lim = 60,
				float TXCO_volt = 0.0f, bool use_LDO = false);

		int begin() override;					// initialize module
		int writePacket(RingSlot* packet) override;	// trasmit packet to broadcast
		int readPacket(RingSlot* packet) override;		// receive packet from broadcast
		int setSyncWord(uint8_t word) override;
		int getSF() const override { return SF_; }		// get used spreading factor
		float getfreq() const override { return freq_; }	// get used frequency
		bool hasPacket() const override { return state_ == RX_DONE; }
		int checkDoneTX() override;
		void moduleINT(void);	// process module's interrupt
		float getRSSI() override { return module_->getRSSI(); }
		float getSNR() override { return module_->getSNR(); }
		bool canAcceptPacket() const override {	return module_tx_buffer_.getPackCount() < 4; }
		void poll() override;

	private:
		ModuleType* module_;	// module's object
		int dio_pin_;		// interrupt pin
		int cs_pin_;		// control slave pin
		int SF_;		// spreading factor value
		float freq_;		// frequency used by the module
		float bandwidth_;
		int coding_rate_;
		int amp_lim_;
		float TXCO_volt_;
		bool use_LDO_;
		int tx_power_;		// output power
		int preamble_len_;	// lenght of the LoRa preamble
		volatile RadioState state_;
		CreateRingBuffer<4> module_tx_buffer_; // Локальный TX-буфер конкретного радиомодуля
};

#include "PhysLayer.hpp"

#endif
