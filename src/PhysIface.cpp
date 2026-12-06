#include "PhysLayer.h"

int PhysIface::modules_count_ = 0;
PhysIface::RegModule PhysIface::modules_[MAX_MODULE_COUNT] = {};

// ----- RL interrupts processing -----
void PhysIface::modulesIntr(void) {	
	for (int module = 0; module < modules_count_; module++) {
		if (modules_[module].mod_ptr != nullptr && modules_[module].pin >= 0) {
			if (digitalRead(modules_[module].pin) == HIGH) {
				modules_[module].mod_ptr->moduleINT();
			}
		}
	}
}

// ------ Return modules to RX state -------
PhysIface::ModuleError PhysIface::processDoneTX() {
	ModuleError result = {RADIOLIB_ERR_NONE, nullptr};
	for (uint8_t idx = 0; idx < modules_count_; idx++) {
		if (modules_[idx].mod_ptr != nullptr) {
			int state = modules_[idx].mod_ptr->checkDoneTX();

			if (state != RADIOLIB_ERR_NONE && result.error == RADIOLIB_ERR_NONE) {
				result.error = state;
				result.module = modules_[idx].mod_ptr;
			}
		}
	}

	return result;
}
