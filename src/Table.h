#ifndef MESH_H
#define MESH_H

#include <cstdint>
#include "RadioLib.h"
#include "PhysLayer.h"
#include "Buffer.h"
#include "Header.h"

//		ТАБЛИЦЫ МАРШРУТИЗАЦИИ

// -------- Количество строк в каждой из таблиц --------

enum RoutingTableCapacity {
	FIRST_NEIGHBOR_CAPACITY = 30,
	SECOND_NEIGHBOR_CAPACITY = 200,
	PENDING_RREP_CAPACITY = 10
};

// -------- Ошибки таблицы маршрутизации --------

enum RoutingTableErrors {
	ROUTING_OK = 0,
	ROUTING_FULL = -1,
	ROUTING_NOT_FOUND = -2,
	ROUTING_INVALID_ENTRY = -3
};

// --- Таблица соседей 1-го круга ---

struct NeighborEntry {
	uint16_t node_addr;	// адрес конечного узла
	uint8_t metric;		// метрика канала
	uint8_t iface_idx;	// индекс физического интерфейса 

	NeighborEntry(uint16_t addr = SERVICE_ADDR,
				  uint8_t metric = 0,
				  uint8_t iface = 0);

	bool sameKey(const NeighborEntry& other) const;
	bool isEmpty() const;
	bool usesNeighbor(uint16_t addr) const;
};

// - Таблица соседей 2-го круга -

struct RouteEntry : public NeighborEntry {
	uint16_t next_hop_addr;	// адрес соседа, через которого будет осуществляться передача

	RouteEntry(uint16_t dst = SERVICE_ADDR,
			uint8_t metric = 0,
			uint16_t next_hop = SERVICE_ADDR,
			uint8_t iface = 0);

	bool sameKey(const RouteEntry& other) const;
	bool usesNeighbor(uint16_t addr) const;
};

// -------- Логика таблицы маршрутизации --------

template <typename EntryType, uint16_t CAPACITY>
class RoutingTable {
	public:
		int findByAddr(uint16_t addr) const;		// Поиск первой записи с заданным адресом.
		int find(const EntryType& key) const;		// Поиск записи по полному ключу.
		int findBest(uint16_t addr) const;		// Поиск записи с наилучшей метрикой.
		int write(const EntryType& entry);		// Добавление новой записи или обновление существующей.
		int update(const EntryType& entry);		// Обновление только существующей записи.
		int remove(const EntryType& key);		// Удаление записи по полному ключу.
		uint8_t removeByAddr(uint16_t addr);		// Удаление всех записей с заданным адресом.
		uint8_t removeByNeighbor(uint16_t addr);	// Удаление всех маршрутов через заданного соседа.
		EntryType& get(uint16_t index);			// Получение записи по индексу.
		uint8_t getCount() const;	// Количество занятых записей.
		void clear();			// Очистка таблицы.

	private:
		EntryType entries_[CAPACITY] = {};
};

typedef RoutingTable<NeighborEntry, FIRST_NEIGHBOR_CAPACITY>
	FirstNeighborTable;

typedef RoutingTable<RouteEntry, SECOND_NEIGHBOR_CAPACITY>
	SecondNeighborTable;

typedef RoutingTable<RouteEntry, PENDING_RREP_CAPACITY>
	PendingRREPTable;

#include "Table.hpp"

#endif
