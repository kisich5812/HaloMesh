# Подсистема буферов

Подсистема буферов отвечает за временное хранение пакетов перед обработкой или отправкой. Она включает два типа буферов:

- **RingBuffer** — кольцевой буфер с принципом FIFO и поддержкой выборочного удаления.
- **SlottedBuffer** — буфер с независимыми слотами для хранения пакетов, ожидающих ACK или RREP.

## Структуры данных

Коды состояний и ошибок операций с буферами задаются перечислением `BufferStates`.

```cpp
enum BufferStates {
	BUF_OK = 0,
	BUFFER_OVERFLOW = -1,
	NULL_PTR_ERR = -2,
	ERR_NO_PACK = -3,
	NO_TIMEOUT = -4
};
```

Тип ожидаемого ответа, для которого сохраняется пакет, задаётся перечислением `PendingType`.

```cpp
enum PendingType {
	PEND_ACK = 0,
	PEND_RREP = 1
};
```

Слот кольцевого буфера (выровнен по 4 байтам):

```cpp
struct alignas(4) RingSlot {
	uint8_t packet[256] = {0};
	uint16_t len = 0;
	int8_t rssi = 0;
	int8_t snr = 0;
	uint8_t iface = 0;
};
```

Метаданные сообщения в слоте `RingBuffer`, используемые при группировке мультипакетов:

```cpp
struct RingMetadata {
	uint16_t dst_addr;
	uint8_t data_len;
	int8_t index;
};
```

Слот буфера ожидающих пакетов, расширяющий `RingSlot` служебными полями:

```cpp
struct PendingSlot : public RingSlot {
	uint32_t send_time : 24;
	uint32_t retries   : 7;
	uint32_t type      : 1;
};
```

## Кольцевой буфер — RingBuffer

Кольцевой буфер использует переданный ему массив `RingSlot`. Память для хранения слотов выделяется шаблонным классом `CreateRingBuffer<capacity>`, позволяющим создать буфер заданной ёмкости без внешнего объявления массива.

```cpp
class RingBuffer {
public:
	RingBuffer(RingSlot* storage, int capacity);
	RingSlot read();
	RingSlot readIndex(uint8_t index);
	uint8_t getMetadata(RingMetadata* metadata);
	int removeIndices(const int8_t* indices, uint8_t count);
	int write(RingSlot* packet);
	int getPackCount() const;
	bool bufferFull() const;

private:
	int head_ = 0;
	int tail_ = 0;
	int capacity_;
	RingSlot* buffer_;
};
```

`head_` указывает на последний записанный слот, а `tail_` — на слот, который будет прочитан следующим. При достижении конца массива индексы переходят к его началу.

Реализация позволяет использовать все слоты массива. Для различения пустого буфера и буфера с одним пакетом используется поле `len`: при `head_ == tail_` значение `len == 0` означает пустой буфер, а `len > 0` — наличие одного пакета.

### Методы

**`RingBuffer(RingSlot* storage, int capacity)`**

**Описание:** Инициализирует кольцевой буфер.

**Логика:** Сохраняет указатель на массив слотов и его ёмкость.

---

**`int write(RingSlot* packet)`**

**Описание:** Добавляет пакет в конец очереди.

**Логика:** Проверяет указатель на `nullptr`. Если `(head_ + 1) % capacity_ == tail_` и текущий слот `head_` занят, возвращает `BUFFER_OVERFLOW`. Иначе при занятом текущем слоте сдвигает `head_` на следующую позицию и записывает пакет.

---

**`RingSlot read()`**

**Описание:** Извлекает первый пакет из очереди.

**Логика:** Если `head_ != tail_`, читает слот `tail_`, очищает его и сдвигает `tail_` на следующую позицию. Если индексы совпадают и `len > 0`, извлекает и очищает единственный пакет. При пустом буфере возвращает пустой слот.

---

**`RingSlot readIndex(uint8_t index)`**

**Описание:** Читает пакет по физическому индексу в массиве без его удаления.

**Логика:** Проверяет, что `index < capacity_`, и возвращает копию `buffer_[index]`. При выходе за границы возвращает пустой слот.

---

**`uint8_t getMetadata(RingMetadata* metadata)`**

**Описание:** Заполняет массив метаданных для всех пакетов в буфере и возвращает их количество.

**Логика:** Проходит по всем занятым слотам от `tail_` в порядке очереди. Интерпретирует начало `packet` как `MessageHeader`, копирует `dst_addr`, `data_len` и физический индекс слота в `metadata[i]`.

---

**`int removeIndices(const int8_t* indices, uint8_t count)`**

**Описание:** Удаляет пакеты по списку физических индексов и уплотняет очередь.

**Логика:** Очищает слоты по переданным индексам (значения `-1` пропускаются). Затем за один проход от `tail_` сдвигает оставшиеся занятые слоты к началу очереди без разрывов и пересчитывает `head_`.

---

**`int getPackCount() const`**

**Описание:** Возвращает количество пакетов в буфере.

**Логика:** Если `buffer_[head_].len == 0`, возвращает `0`. В остальных случаях вычисляет циклическое расстояние `(capacity_ + head_ - tail_) % capacity_ + 1`.

---

**`bool bufferFull() const`**

**Описание:** Проверяет заполненность буфера.

**Логика:** Возвращает `true`, если `getPackCount() == capacity_`.

## Буфер ожидающих пакетов — SlottedBuffer

`SlottedBuffer` хранит пакеты в независимых слотах массива `PendingSlot`. Порядок FIFO не используется: операции выполняются линейным поиском по массиву.

Основное назначение — хранение пакетов, ожидающих подтверждения ACK или ответа RREP. Память для слотов выделяется шаблонным классом `CreateSlottedBuffer<capacity>`.

```cpp
class SlottedBuffer {
public:
	SlottedBuffer(PendingSlot* storage, int capacity);

	int write(PendingSlot* packet);
	int confirmACK(uint16_t addr, uint8_t seq_num);
	PendingSlot readPendPack(uint16_t dst_addr);

	PendingSlot read();
	PendingSlot readIndex(int index);
	int checkTimeout(uint32_t now, uint32_t time = 3000, PendingType type = PEND_ACK);
	bool hasPendACK(uint16_t dst_addr, uint8_t seq_num) const;
	bool hasPendRREP(uint16_t dst_addr) const;

private:
	int capacity_;
	PendingSlot* buffer_;
};
```

### Методы

**`SlottedBuffer(PendingSlot* storage, int capacity)`**

**Описание:** Инициализирует буфер ожидающих пакетов.

**Логика:** Сохраняет указатель на массив слотов и его ёмкость.

---

**`int write(PendingSlot* packet)`**

**Описание:** Записывает пакет, ожидающий ACK или RREP.

**Логика:** Последовательно ищет первый свободный слот (`len == 0`) и копирует в него пакет. При отсутствии свободных слотов возвращает `BUFFER_OVERFLOW`.

---

**`int confirmACK(uint16_t addr, uint8_t seq_num)`**

**Описание:** Удаляет пакет, для которого получено подтверждение ACK.

**Логика:** Просматривает слоты длиной не меньше `sizeof(MessageHeader)`, читая `MessageHeader` через `reinterpret_cast`. При совпадении `dst_addr == addr`, `seq_num` и `type == PEND_ACK` очищает слот и возвращает `BUF_OK`. Иначе возвращает `ERR_NO_PACK`.

---

**`PendingSlot readPendPack(uint16_t dst_addr)`**

**Описание:** Извлекает первый пакет, ожидающий ответа RREP для указанного адреса назначения.

**Логика:** Просматривает слоты длиной не меньше `sizeof(MessageHeader)`. При совпадении `header->dst_addr == dst_addr` и `type == PEND_RREP` копирует слот, очищает его в буфере и возвращает. Иначе возвращает пустой слот.

---

**`PendingSlot read()`**

**Описание:** Извлекает первый непустой слот буфера.

**Логика:** Находит первый слот с `len > 0`, очищает его и возвращает копию.

---

**`PendingSlot readIndex(int index)`**

**Описание:** Извлекает слот по указанному индексу.

**Логика:** Проверяет границы массива, копирует и очищает `buffer_[index]`. При некорректном индексе возвращает пустой слот.

---

**`int checkTimeout(uint32_t now, uint32_t time = 3000, PendingType type = PEND_ACK)`**

**Описание:** Находит первый пакет заданного типа (`PEND_ACK` или `PEND_RREP`), время ожидания которого превысило `time`.

**Логика:** Проверяет занятые слоты с `buffer_[idx].type == type`. Прошедшее время вычисляется в 24-битной арифметике по маске `0x00FFFFFF` с учётом переполнения. Возвращает индекс первого просроченного слота без его удаления или `NO_TIMEOUT`.

---

**`bool hasPendACK(uint16_t dst_addr, uint8_t seq_num) const`**

**Описание:** Проверяет наличие в буфере пакета, ожидающего ACK для пары `(dst_addr, seq_num)`.

**Логика:** Просматривает слоты с `len >= sizeof(MessageHeader)` и возвращает `true` при совпадении `dst_addr`, `seq_num` и `type == PEND_ACK`.

---

**`bool hasPendRREP(uint16_t dst_addr) const`**

**Описание:** Проверяет наличие в буфере хотя бы одного пакета, ожидающего RREP для `dst_addr`.

**Логика:** Просматривает слоты с `len >= sizeof(MessageHeader)` и возвращает `true` при совпадении `dst_addr` и `type == PEND_RREP`.
