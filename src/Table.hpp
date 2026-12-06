#ifndef MESH_HPP
#define MESH_HPP

#include "Table.h"
#include <cstdint>

// Строка таблицы соседей 1-го круга

inline NeighborEntry::NeighborEntry(uint16_t addr, uint8_t value, uint8_t iface)
:	node_addr(addr),
	metric(value),
	iface_idx(iface)
{}

inline bool NeighborEntry::sameKey(const NeighborEntry& other) const {
	return node_addr == other.node_addr && iface_idx == other.iface_idx;
}

inline bool NeighborEntry::isEmpty() const {
	return node_addr == SERVICE_ADDR;
}

inline bool NeighborEntry::usesNeighbor(uint16_t addr) const {
	return node_addr == addr;
}

// Строка таблицы соседей 2-го уровня

inline RouteEntry::RouteEntry(uint16_t dst, uint8_t value, uint16_t next_hop, uint8_t iface)
:	NeighborEntry(dst, value, iface),
	next_hop_addr(next_hop)
{}

inline bool RouteEntry::sameKey(const RouteEntry& other) const {
	return node_addr == other.node_addr &&
		next_hop_addr == other.next_hop_addr &&
		iface_idx == other.iface_idx;
}

inline bool RouteEntry::usesNeighbor(uint16_t addr) const {
	return next_hop_addr == addr;
}

// Методы таблицы маршрутизации

template <typename EntryType, uint16_t CAPACITY>
int RoutingTable<EntryType, CAPACITY>::findByAddr(uint16_t addr) const {
	if (addr == SERVICE_ADDR) return ROUTING_NOT_FOUND;

	for (uint16_t idx = 0; idx < CAPACITY; idx++)
		if (entries_[idx].node_addr == addr) return idx;
	
	return ROUTING_NOT_FOUND;
}

template <typename EntryType, uint16_t CAPACITY>
int RoutingTable<EntryType, CAPACITY>::find(const EntryType& key) const {
	if (key.isEmpty()) return ROUTING_NOT_FOUND;

	for (uint16_t idx = 0; idx < CAPACITY; idx++)
		if (entries_[idx].sameKey(key)) return idx;
	
	return ROUTING_NOT_FOUND;
}

template <typename EntryType, uint16_t CAPACITY>
int RoutingTable<EntryType, CAPACITY>::findBest(uint16_t addr) const {
	int best_idx = ROUTING_NOT_FOUND;
	uint8_t best_metric = 0;

	for (uint16_t idx = 0; idx < CAPACITY; idx++) {
		if (entries_[idx].node_addr == addr && entries_[idx].metric > best_metric) {
			best_metric = entries_[idx].metric;
			best_idx = idx;
		}
	}

	return best_idx;
}

template <typename EntryType, uint16_t CAPACITY>
int RoutingTable<EntryType, CAPACITY>::write(const EntryType& entry) {
	if (entry.isEmpty()) return ROUTING_INVALID_ENTRY;
	int idx = find(entry);
	if (idx == ROUTING_NOT_FOUND) for (idx = 0; idx < CAPACITY && !entries_[idx].isEmpty(); idx++);
	if (idx == CAPACITY) return ROUTING_FULL;

	entries_[idx] = entry;
	return ROUTING_OK;
}

template <typename EntryType, uint16_t CAPACITY>
int RoutingTable<EntryType, CAPACITY>::update(const EntryType& entry) {
	int idx = find(entry);
	if (idx == ROUTING_NOT_FOUND) return ROUTING_NOT_FOUND;

	entries_[idx] = entry;
	return ROUTING_OK;
}

template <typename EntryType, uint16_t CAPACITY>
int RoutingTable<EntryType, CAPACITY>::remove(const EntryType& key) {
	int idx = find(key);
	if (idx == ROUTING_NOT_FOUND) return ROUTING_NOT_FOUND;

	entries_[idx] = EntryType();
	return ROUTING_OK;
}

template <typename EntryType, uint16_t CAPACITY>
uint8_t RoutingTable<EntryType, CAPACITY>::removeByAddr(uint16_t addr) {
	if (addr == SERVICE_ADDR) return 0;

	uint8_t removed = 0;
	for (uint16_t idx = 0; idx < CAPACITY; idx++) {
		if (entries_[idx].node_addr == addr) {
			entries_[idx] = EntryType();
			removed++;
		}
	}

	return removed;
}

template <typename EntryType, uint16_t CAPACITY>
uint8_t RoutingTable<EntryType, CAPACITY>::removeByNeighbor(uint16_t addr) {
	if (addr == SERVICE_ADDR) return 0;

	uint8_t removed = 0;
	for (uint16_t idx = 0; idx < CAPACITY; idx++) {
		if (entries_[idx].usesNeighbor(addr)) {
			entries_[idx] = EntryType();
			removed++;
		}
	}

	return removed;
}

template <typename EntryType, uint16_t CAPACITY>
EntryType& RoutingTable<EntryType, CAPACITY>::get(uint16_t index) {
	return entries_[index];
}

template <typename EntryType, uint16_t CAPACITY>
uint8_t RoutingTable<EntryType, CAPACITY>::getCount() const {
	uint8_t count = 0;

	for (uint16_t idx = 0; idx < CAPACITY; idx++) {
		if (!entries_[idx].isEmpty())
			count++;
	}

	return count;
}

template <typename EntryType, uint16_t CAPACITY>
void RoutingTable<EntryType, CAPACITY>::clear() {
	for (uint16_t idx = 0; idx < CAPACITY; idx++)
		entries_[idx] = EntryType();
}

#endif
