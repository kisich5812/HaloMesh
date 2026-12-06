# Сетевой уровень — MeshNet

Подсистема `MeshNet` объединяет физический уровень, буферы и таблицы маршрутизации в единый стек узла. Реализует приём кадров, расчёт метрик, мультипакетирование, реактивный поиск маршрутов (`RREQ` / `RREP`), обработку подтверждений `ACK` с повторными передачами и дедупликацию сообщений.

Подсистема включает два класса:

- **DedupCache** — кэш дедупликации сообщений по паре `(src_addr, seq_num)` с устареванием записей.
- **MeshNet** — основной класс узла сети с синхронной моделью обслуживания через `poll(now_ms)`.

## Константы и структуры данных

Параметры буферов, таймаутов и кэшей задаются в `MeshNet.h`:

| Константа | Значение | Назначение |
|---|---:|---|
| `TX_CAPACITY` | 20 | Вместимость исходящего буфера `tx_buffer_` |
| `RX_CAPACITY` | 8 | Вместимость входящего буфера `rx_buffer_` |
| `ACK_CAPACITY` | 8 | Вместимость приоритетного буфера `ack_buffer_` |
| `ACK_TIMEOUT_MS` | 3000 | Таймаут ожидания `ACK`, мс |
| `RREP_TIMEOUT_MS` | 4000 | Таймаут ожидания `RREP`, мс |
| `MAX_ACK_RETRIES` | 3 | Максимальное число повторных отправок при отсутствии `ACK` |
| `MAX_RREP_RETRIES` | 2 | Максимальное число повторных `RREQ` |
| `DEDUP_CACHE_CAPACITY` | 50 | Вместимость одного кэша `DedupCache` |
| `DEDUP_TTL_MS` | 30000 | Время хранения записи в `bcast_dedup_`, мс |
| `ACK_DEDUP_TTL_MS` | 12000 | Время хранения записи в `ack_dedup_`, мс |

Описание выбранного маршрута:

```cpp
struct MeshRoute {
	uint16_t next_hop_addr;
	uint8_t iface_idx;
	uint8_t metric;
};
```

Коды ошибок операций настройки и управления:

```cpp
enum MeshNetErrors {
	MESHNET_OK = 0,
	MESHNET_NO_ROUTE = -1,
	MESHNET_NO_INTERFACE = -2,
	MESHNET_TX_BUFFER_ERROR = -3
};
```

Статусы, возвращаемые методом `poll()`:

```cpp
enum MeshPollStatus : uint8_t {
	MESH_OK = 0,
	MESH_RECEIVED_DATA = 1,
	MESH_ERR_ACK_TIMEOUT = 2,
	MESH_ERR_NO_ROUTE = 3
};
```

- `MESH_OK` — такт выполнен без ошибок, новых пользовательских данных нет.
- `MESH_RECEIVED_DATA` — приняты пользовательские данные, доступные через `readRcvData()`.
- `MESH_ERR_ACK_TIMEOUT` — исчерпаны попытки повторной отправки пакета, ожидавшего `ACK`.
- `MESH_ERR_NO_ROUTE` — исчерпаны попытки поиска маршрута (`RREQ`), отложенный пакет сброшен.

## Кэш дедупликации — DedupCache

Хранит пары `(src_addr, seq_num)` с 24-битной меткой времени в статическом массиве `DedupEntry`.

```cpp
struct DedupEntry {
	uint32_t seq_num   : 8;
	uint32_t timestamp : 24;
	uint16_t src_addr  = SERVICE_ADDR;
	uint16_t reserved  = 0;
};

class DedupCache {
public:
	explicit DedupCache(uint32_t ttl_ms = DEDUP_TTL_MS);

	bool seenRecently(uint16_t src_addr, uint8_t seq_num, uint32_t now_ms);
	void record(uint16_t src_addr, uint8_t seq_num, uint32_t now_ms);
	void clear();

private:
	DedupEntry entries_[DEDUP_CACHE_CAPACITY] = {};
	uint32_t ttl_ms_;

	void purgeExpired(uint32_t now24);
};
```

### Методы

**`DedupCache(uint32_t ttl_ms = DEDUP_TTL_MS)`**

**Описание:** Инициализирует кэш с заданным временем жизни записей.

**Логика:** Сохраняет `ttl_ms_`, слоты массива инициализируются адресом `SERVICE_ADDR`.

---

**`bool seenRecently(uint16_t src_addr, uint8_t seq_num, uint32_t now_ms)`**

**Описание:** Проверяет, встречалась ли пара `(src_addr, seq_num)` за последние `ttl_ms_` миллисекунд.

**Логика:** Для `SERVICE_ADDR` сразу возвращает `false`. Удаляет просроченные записи через `purgeExpired()`, затем линейно ищет совпадение по `src_addr` и `seq_num`.

---

**`void record(uint16_t src_addr, uint8_t seq_num, uint32_t now_ms)`**

**Описание:** Добавляет или обновляет запись в кэше.

**Логика:** Удаляет просроченные записи через `purgeExpired()`. При наличии существующей пары обновляет `timestamp`. Иначе записывает в первый свободный слот (`SERVICE_ADDR`); при полном кэше перезаписывает самую старую запись.

---

**`void clear()`**

**Описание:** Полностью очищает кэш.

**Логика:** Сбрасывает все записи массива в состояние по умолчанию (`src_addr = SERVICE_ADDR`).

---

**`void purgeExpired(uint32_t now24)`**

**Описание:** Удаляет устаревшие записи кэша.

**Логика:** Для каждой занятой записи вычисляет возраст по 24-битной маске `(now24 - timestamp) & 0x00FFFFFFu`. Если возраст превышает `ttl_ms_`, очищает слот.

## Основной класс — MeshNet

### Объявление класса

```cpp
class MeshNet {
public:
	explicit MeshNet(uint16_t node_addr);

	int addModule(PhysIface* iface);
	MeshPollStatus poll(uint32_t now_ms);
	bool announceNode();
	bool leaveNetwork();
	int sendData(const uint8_t* data, uint16_t len, uint16_t dst_addr, bool ack_req);
	uint16_t getAddress() const;
	uint8_t getIfaceCount() const;
	const uint8_t* readRcvData(uint16_t& out_len);

	FirstNeighborTable& firstNeighbors();
	SecondNeighborTable& secondNeighbors();

private:
	bool findRoute(uint16_t dst_addr, MeshRoute& route);
	bool routeUnicasts(uint32_t now_ms);
	void sendRREQ(uint16_t target_addr);
	MeshPollStatus processPendingTimeouts(uint32_t now_ms);
	void readFromIfaces();
	float calcQueueFactor(uint8_t used_slots, uint8_t capacity);
	uint8_t calcMetric(uint8_t current_metric, int8_t rssi, int8_t snr, bool is_transit);
	uint8_t processMetric(RingSlot* slot, uint8_t iface_idx);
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
```

### Внутренние буферы и таблицы

- `ifaces_[MAX_MODULE_COUNT]` — массив указателей на зарегистрированные физические интерфейсы.
- `tx_buffer_` (`CreateRingBuffer<TX_CAPACITY>`) — общая очередь исходящих и транзитных сообщений.
- `rx_buffer_` (`CreateRingBuffer<RX_CAPACITY>`) — очередь принятых сырых радиокадров.
- `ack_buffer_` (`CreateRingBuffer<ACK_CAPACITY>`) — приоритетная очередь исходящих `ACK_MSG`.
- `pending_buffer_` (`CreateSlottedBuffer<PENDING_RREP_CAPACITY>`) — слотовый буфер пакетов, ожидающих `ACK` (`PEND_ACK`) или `RREP` (`PEND_RREP`).
- `first_neighbors_`, `second_neighbors_`, `pending_rrep_table_` — таблицы маршрутизации.
- `received_data_[RCV_BUF_SIZE]` — плоский буфер принятых пользовательских сообщений для выдачи приложению (`RCV_BUF_SIZE = RX_CAPACITY * (MAX_PACKET_LEN + 1)`).
- `ack_dedup_` (TTL 12 с) и `bcast_dedup_` (TTL 30 с) — кэши дедупликации.

### Публичные методы

**`MeshNet(uint16_t node_addr)`**

**Описание:** Создаёт экземпляр сетевого узла с заданным адресом.

**Логика:** Сохраняет `node_addr_`; остальные поля, буферы и таблицы инициализируются значениями по умолчанию.

---

**`int addModule(PhysIface* iface)`**

**Описание:** Подключает физический радиоинтерфейс к узлу.

**Логика:** Если достигнут предел `MAX_MODULE_COUNT`, возвращает `MESHNET_NO_INTERFACE`. Иначе сохраняет указатель в `ifaces_` и возвращает назначенный индекс интерфейса.

---

**`MeshPollStatus poll(uint32_t now_ms)`**

**Описание:** Выполняет один полный такт обслуживания сети. Аргумент `now_ms` задаёт текущее системное время в миллисекундах.

**Логика:** Последовательно выполняет 5 шагов:
1. Вызывает `checkDoneTX()` на всех подключённых интерфейсах.
2. Запускает `processRX(now_ms)` для приёма и разбора входящих кадров.
3. Запускает `processPendingTimeouts(now_ms)` для обработки таймаутов `ACK` и `RREP`.
4. Вызывает `routeUnicasts(now_ms)` для маршрутизации, упаковки мультипакетов и передачи их в интерфейсы.
5. Вызывает `poll()` на всех подключённых интерфейсах для старта физической передачи.

При наличии принятых пользовательских данных возвращает `MESH_RECEIVED_DATA` с приоритетом над кодами таймаутов; иначе возвращает статус `processPendingTimeouts()`.

---

**`int sendData(const uint8_t* data, uint16_t len, uint16_t dst_addr, bool ack_req)`**

**Описание:** Помещает пользовательские данные в очередь отправки. Возвращает количество байт, успешно записанных в `tx_buffer_`.

**Логика:** При `data == nullptr` или `len == 0` возвращает `0`. Один раз до начала цикла вычисляет стартовую `path_metric` с поправкой на текущую загруженность `tx_buffer_`. Разбивает данные на фрагменты длиной до `MAX_MSG_DATA_LEN`, формирует `MessageHeader` с типом `USER_MSG`, инкрементируя `tx_seq_num_`, и записывает слоты в `tx_buffer_`. При переполнении `tx_buffer_` прерывает цикл и возвращает объём уже принятых байт.

---

**`const uint8_t* readRcvData(uint16_t& out_len)`**

**Описание:** Возвращает указатель на буфер принятых за последний такт пользовательских сообщений и записывает его размер в `out_len`.

**Логика:** Если данных нет (`!has_rcv_data_` или `rcv_write_pos_ <= 1`), устанавливает `out_len = 0` и возвращает `nullptr`. Иначе копирует `received_data_` в статический выходной буфер `out_buf`, очищает `received_data_`, сбрасывает флаги и возвращает указатель на `out_buf`.

Формат выходного буфера: `[count (1 Б)][src_addr (2 Б)][data_len (1 Б)][payload (data_len Б)]...`.

---

**`bool announceNode()` / `bool leaveNetwork()`**

**Описание:** Формируют широковещательное объявление о появлении узла (`NODE_ANNOUNCE_MSG`) или уведомление о штатном отключении (`NODE_LEAVE_MSG`).

**Логика:** Создают пустое сообщение (`data_len = 0`) на `BROADCAST_ADDR` с `TTL = DEFAULT_TTL` и `path_metric = PATH_METRIC_IDEAL` и записывают его в `tx_buffer_`. Возвращают `true` при `BUF_OK`.

---

**`uint16_t getAddress() const` / `uint8_t getIfaceCount() const` / `firstNeighbors()` / `secondNeighbors()`**

**Описание:** Геттеры адреса узла, числа подключённых интерфейсов и ссылок на таблицы соседей первого и второго кругов.

### Внутренние методы маршрутизации и передачи

**`bool findRoute(uint16_t dst_addr, MeshRoute& route)`**

**Описание:** Находит лучший известный маршрут к `dst_addr` и заполняет структуру `route`.

**Логика:** Вызывает `findBest(dst_addr)` в `first_neighbors_` и `second_neighbors_`. Если адрес не найден ни в одной таблице, возвращает `false`. При наличии записей в обеих таблицах выбирает маршрут с большей метрикой (при равенстве приоритет отдаётся прямому соседу из первого круга).

---

**`bool routeUnicasts(uint32_t now_ms)`**

**Описание:** Отправляет приоритетные `ACK`, широковещательные и адресные сообщения из буферов в физические интерфейсы.

**Логика:**
1. Обрабатывает `ack_buffer_`: для каждого `ACK_MSG` ищет маршрут, оборачивает в одиночный кадр (`msg_count = 1`) и передаёт в `iface->writePacket()`. Неотправленные `ACK` возвращаются в `ack_buffer_`.
2. В цикле снимает метаданные `tx_buffer_` через `getMetadata()`:
   - **Broadcast (`dst_addr == BROADCAST_ADDR`):** формирует одиночный кадр, записывает во все интерфейсы с `canAcceptPacket()` и удаляет слот из `tx_buffer_`.
   - **Маршрут не найден:** переносит сообщение в `pending_buffer_` с типом `PEND_RREP`. Если поиск для этого адреса ещё не запущен (`!hasPendRREP`), вызывает `sendRREQ(dst_addr)`.
   - **Маршрут найден:** собирает все сообщения из `tx_buffer_` с тем же `(iface_idx, next_hop_addr)` в один радиокадр в пределах `MAX_PACKET_LEN`. После успешного `iface->writePacket()` копирует отправленные собственные `USER_MSG` с `ACK_REQ == 1` в `pending_buffer_` с типом `PEND_ACK` (если их там ещё нет) и удаляет отправленные слоты через `removeIndices()`.
3. После каждого удаления из `tx_buffer_` цикл перезапускает сбор метаданных для корректной работы со сдвинутыми индексами и завершается, когда за полный проход ничего не отправлено.

---

**`void sendRREQ(uint16_t target_addr)`**

**Описание:** Формирует и ставит в `tx_buffer_` широковещательный запрос маршрута `RREQ_MSG`.

**Логика:** Игнорирует `SERVICE_ADDR`, `BROADCAST_ADDR` и собственный адрес. Записывает 2 байта `target_addr` в `payload`, задаёт `dst_addr = BROADCAST_ADDR` и стартовую `path_metric` с учётом `calcQueueFactor()`.

---

**`MeshPollStatus processPendingTimeouts(uint32_t now_ms)`**

**Описание:** Проверяет истекшие таймауты в `pending_buffer_` и инициирует повторные передачи.

**Логика:**
- Для просроченных слотов `PEND_ACK`: при `retries < MAX_ACK_RETRIES` кладёт копию в `tx_buffer_`, увеличивает `retries`, обновляет `send_time` и возвращает слот в `pending_buffer_` (при переполнении `tx_buffer_` возвращает слот без инкремента и выходит). При исчерпании попыток отбрасывает пакет и выставляет `MESH_ERR_ACK_TIMEOUT`.
- Для просроченных слотов `PEND_RREP`: при `retries < MAX_RREP_RETRIES` увеличивает `retries`, обновляет `send_time`, возвращает слот в `pending_buffer_` и повторно вызывает `sendRREQ()`. При исчерпании попыток отбрасывает пакет и выставляет `MESH_ERR_NO_ROUTE` (если статус ещё `MESH_OK`).

### Внутренние методы приёма и метрик

**`void readFromIfaces()`**

**Описание:** Вычитывает готовые радиокадры со всех интерфейсов в `rx_buffer_`.

**Логика:** Обходит `ifaces_`, пока `rx_buffer_` не заполнен. При `iface->hasPacket()` вызывает `readPacket()`, считывает RSSI и SNR с ограничением диапазона `[-128, 127]` и округлением до `int8_t`, записывает `iface` и сохраняет слот в `rx_buffer_`.

---

**`bool isFrameValid(const RingSlot& slot) const`**

**Описание:** Проверяет структурную целостность принятого радиокадра.

**Логика:** Проверяет `slot.len >= sizeof(FrameHeader)` и `frame->msg_count > 0`, затем последовательно проверяет, что все `msg_count` заголовков `MessageHeader` и их `data_len` полностью укладываются в `slot.len`.

---

**`float calcQueueFactor(uint8_t used_slots, uint8_t capacity)` / `uint8_t calcMetric(...)`**

**Описание:** Вычисляют коэффициент загруженности очереди и обновлённую сквозную метрику пути.

**Логика:** Вспомогательные функции `calcRssiFactor()` и `calcSnrFactor()` переводят RSSI и SNR в множители на отрезках `[0.1, 1.0]` и `[0.15, 1.0]`. `calcQueueFactor()` возвращает `1.0` при заполнении очереди до 25% и линейно снижает коэффициент до `0.35` при полном заполнении. `calcMetric()` перемножает `current_metric` на эти коэффициенты (учитывая очередь при `is_transit == true`) и ограничивает результат диапазоном `[1, 255]`.

---

**`uint8_t processMetric(RingSlot* slot, uint8_t iface_idx)`**

**Описание:** Пассивно обновляет таблицы соседей по принятому кадру и возвращает пересчитанную метрику.

**Логика:** Считает прямую метрику до `frame->tx_addr` и обновляет `first_neighbors_` со сглаживанием `smoothMetric()` (усреднение старого и нового значения). Затем для каждого вложенного сообщения пересчитывает `path_metric` (с учётом очереди для транзита) и обновляет `second_neighbors_` для `msg->src_addr` через `prev_hop = frame->tx_addr` со сглаживанием.

---

**`bool processRX(uint32_t now_ms)`**

**Описание:** Выполняет полный цикл разбора входящих кадров. Возвращает `true`, если приняты пользовательские данные.

**Логика:** Вызывает `readFromIfaces()`, очищает `received_data_` и устанавливает `rcv_write_pos_ = 1` (байт 0 — счётчик сообщений). Для каждого валидного кадра из `rx_buffer_` вызывает `processMetric()`, затем обходит вложенные сообщения: для `BROADCAST_ADDR` проверяет и обновляет `bcast_dedup_`, после чего передаёт сообщение соответствующему обработчику `handle*`.

### Обработчики сообщений

**`void handleUserMessage(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric, uint32_t now_ms)`**

**Описание:** Обрабатывает входящее `USER_MSG`.

**Логика:** Если сообщение адресовано текущему узлу или `BROADCAST_ADDR`: для unicast с `ACK_REQ == 1` проверяет `ack_dedup_` (при дубликате повторно вызывает `handleAckRequest()` и выходит без записи данных); дописывает `[src_addr][data_len][payload]` в `received_data_` и при `ACK_REQ == 1` вызывает `handleAckRequest()`. Если сообщение чужое или broadcast и `TTL > 1`, передаёт его в `handleForwardMessage()`.

---

**`void handleAckMessage(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric)`**

**Описание:** Обрабатывает входящее `ACK_MSG`.

**Логика:** Если `dst_addr == node_addr_`, вызывает `pending_buffer_.confirmACK(msg->src_addr, msg->seq_num)`. Иначе при `TTL > 1` пересылает транзитом через `handleForwardMessage()`.

---

**`void handleAckRequest(const MessageHeader* msg)`**

**Описание:** Формирует ответное подтверждение `ACK_MSG` и кладёт его в `ack_buffer_`.

**Логика:** Заполняет заголовок с `dst_addr = msg->src_addr`, `seq_num = msg->seq_num`, `data_len = 0` и стартовой метрикой с учётом `calcQueueFactor()`, затем записывает слот в `ack_buffer_`.

---

**`void handleForwardMessage(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric)`**

**Описание:** Подготавливает транзитное сообщение к ретрансляции.

**Логика:** Проверяет `TTL > 1` и корректность `data_len` / `payload`, копирует заголовок и данные в `RingSlot`, уменьшает `TTL` на 1, записывает `path_metric = updated_metric` и помещает слот в `tx_buffer_`.

---

**`void handleRREQ(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric)`**

**Описание:** Обрабатывает запрос маршрута `RREQ_MSG`.

**Логика:** Извлекает 2-байтный `target_addr` из `payload`. Если `target_addr == node_addr_` или маршрут известен (`findRoute`), формирует ответ `RREP_MSG` на `msg->src_addr` с `target_addr` в `payload` и метрикой с поправкой на очередь, и записывает его в `tx_buffer_`. Иначе при `TTL > 1` пересылает `RREQ` дальше через `handleForwardMessage()`.

---

**`void handleRREP(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric)`**

**Описание:** Обрабатывает ответ маршрутизации `RREP_MSG`.

**Логика:** Извлекает `target_addr` из `payload`. Если `target_addr` не является текущим узлом и отсутствует в первом круге, находит маршрут до `msg->src_addr` и записывает маршрут к `target_addr` в `second_neighbors_` (при переполнении — в `pending_rrep_table_`). Если `dst_addr == node_addr_`, переносит все отложенные пакеты к `target_addr` из `pending_buffer_` обратно в `tx_buffer_`. Иначе при `TTL > 1` передаёт `RREP` дальше.

---

**`void handleNodeAnnounce(const MessageHeader* msg, const uint8_t* payload, uint8_t updated_metric)`**

**Описание:** Обрабатывает широковещательное объявление нового узла `NODE_ANNOUNCE_MSG`.

**Логика:** Таблицы к этому моменту уже обновлены в `processMetric()`. При `TTL > 1` ретранслирует сообщение через `handleForwardMessage()`.

---

**`void handleNodeLeave(const MessageHeader* msg, const uint8_t* payload)`**

**Описание:** Обрабатывает уведомление об отключении узла `NODE_LEAVE_MSG`.

**Логика:** Удаляет `msg->src_addr` и все проходящие через него маршруты из `first_neighbors_`, `second_neighbors_` и `pending_rrep_table_`. При `TTL > 1` ретранслирует уведомление через `handleForwardMessage()`.
