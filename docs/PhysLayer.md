# Физический уровень — PhysLayer

Физический уровень обеспечивает взаимодействие сетевой подсистемы с LoRa-модулями. Он построен на базе RadioLib и скрывает особенности конкретного радиомодуля за общим интерфейсом.

Подсистема состоит из двух основных классов:

- **PhysIface** — абстрактный интерфейс физического уровня и общий реестр зарегистрированных модулей.
- **PhysLayer** — шаблонный адаптер над конкретным классом радиомодуля с локальной очередью передачи.

## Состояния радиомодуля

Текущее состояние экземпляра `PhysLayer` хранится в перечислении `RadioState`.

```cpp
enum RadioState : uint8_t {
	PHY_IDLE = 0,
	RX_ACTIVE,
	RX_DONE,
	TX_ACTIVE,
	TX_DONE,
	PHY_ERROR
};
```

- `PHY_IDLE` — модуль ещё не запущен или не прошёл инициализацию.
- `RX_ACTIVE` — модуль находится в режиме приёма.
- `RX_DONE` — получен пакет, ожидающий чтения.
- `TX_ACTIVE` — выполняется передача пакета.
- `TX_DONE` — передача завершена, ожидается обработка её завершения.
- `PHY_ERROR` — ошибка, препятствующая дальнейшей нормальной работе модуля.

Основные переходы:

| Текущее состояние | Событие | Новое состояние |
|---|---|---|
| `PHY_IDLE` | Успешная инициализация и запуск приёма (`begin`) | `RX_ACTIVE` |
| `RX_ACTIVE` | Прерывание модуля (`moduleINT`) | `RX_DONE` |
| `RX_DONE` | Чтение пакета и перезапуск приёма (`readPacket`) | `RX_ACTIVE` |
| `RX_ACTIVE` | Запуск передачи из очереди (`poll`) | `TX_ACTIVE` |
| `TX_ACTIVE` | Прерывание модуля (`moduleINT`) | `TX_DONE` |
| `TX_DONE` | Завершение передачи и перезапуск приёма (`checkDoneTX`) | `RX_ACTIVE` |
| Рабочее состояние | Ошибка `finishTransmit` или `startReceive` | `PHY_ERROR` |

## Общий интерфейс — PhysIface

`PhysIface` задаёт единый интерфейс для всех физических модулей, позволяя сетевому уровню работать с ними независимо от конкретного типа физического модуля.

### Структуры данных

`ModuleError` описывает ошибку обслуживания модуля: код ошибки и указатель на объект.

```cpp
struct ModuleError {
	int error;
	PhysIface* module;
};
```

`RegModule` — запись общего реестра модулей (указатель на интерфейс и номер пина прерывания).

```cpp
struct RegModule {
	PhysIface* mod_ptr;
	int pin;
};
```

### Объявление класса

```cpp
class PhysIface {
public:
	virtual ~PhysIface() = default;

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

	struct ModuleError {
		int error;
		PhysIface* module;
	};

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
```

Реестр модулей общий для всех экземпляров `PhysLayer` и вмещает до `MAX_MODULE_COUNT` (64) записей. Статические поля определены в `PhysIface.cpp`.

### Статические методы

**`static void modulesIntr(void)`**

**Описание:** Общий обработчик аппаратных прерываний DIO1 для всех зарегистрированных модулей.

**Логика:** Перебирает реестр и проверяет уровень сигнала на `pin`. Если уровень `HIGH`, вызывает `moduleINT()` соответствующего объекта. Операции чтения или передачи внутри прерывания не выполняются.

---

**`static ModuleError processDoneTX()`**

**Описание:** Обрабатывает завершение передач на всех зарегистрированных модулях.

**Логика:** Вызывает `checkDoneTX()` для каждого модуля в реестре. Сохраняет код и указатель первой возникшей ошибки, но продолжает обход остальных модулей. При отсутствии ошибок возвращает `{RADIOLIB_ERR_NONE, nullptr}`.

## Физический адаптер — PhysLayer

`PhysLayer<ModuleType>` реализует `PhysIface` для конкретного класса радиомодуля RadioLib. Содержит настройки радиоканала, состояние модуля и локальный кольцевой TX-буфер `module_tx_buffer_` ёмкостью 4 слота.

### Объявление класса

```cpp
template <typename ModuleType>
class PhysLayer : public PhysIface {
public:
	PhysLayer(ModuleType* module, int dio_pin, int cs_pin,
	          int SF = 8, float freq = 868.0f, int tx_power = 10,
	          int preamble_len = 8, float bandwidth = 125.0f,
	          int coding_rate = 5, int amp_lim = 60,
	          float TXCO_volt = 0.0f, bool use_LDO = false);

	int begin() override;
	int writePacket(RingSlot* packet) override;
	int readPacket(RingSlot* packet) override;
	int setSyncWord(uint8_t word) override;
	int getSF() const override;
	float getfreq() const override;
	bool hasPacket() const override;
	int checkDoneTX() override;
	void moduleINT(void) override;
	float getRSSI() override;
	float getSNR() override;
	bool canAcceptPacket() const override;
	void poll() override;

private:
	ModuleType* module_;
	int dio_pin_;
	int cs_pin_;
	int SF_;
	float freq_;
	float bandwidth_;
	int coding_rate_;
	int amp_lim_;
	float TXCO_volt_;
	bool use_LDO_;
	int tx_power_;
	int preamble_len_;
	volatile RadioState state_;
	CreateRingBuffer<4> module_tx_buffer_;
};
```

### Методы

**`PhysLayer(ModuleType* module, int dio_pin, int cs_pin, ...)`**

**Описание:** Создаёт адаптер физического уровня для конкретного радиомодуля.

**Логика:** Сохраняет указатель на объект RadioLib, пины и параметры LoRa. Устанавливает начальное состояние `PHY_IDLE`.

---

**`int begin()`**

**Описание:** Инициализирует радиомодуль и регистрирует его в общем реестре.

**Логика:** Проверяет свободное место в реестре, корректность `dio_pin_` и отсутствие дубликата пина. Вызывает `module_->begin(...)` с синхрословом `0x08` и сохранёнными параметрами. Регистрирует модуль, назначает `PhysIface::modulesIntr` на DIO1, переводит состояние в `RX_ACTIVE` и вызывает `startReceive()`. При ошибке запуска приёма откатывает регистрацию и возвращает `PHY_IDLE`.

---

**`int writePacket(RingSlot* packet)`**

**Описание:** Помещает радиокадр в локальную очередь передачи модуля.

**Логика:** Если `packet == nullptr`, возвращает `RADIOLIB_ERR_INVALID_ARG`. Иначе записывает слот в `module_tx_buffer_` и возвращает результат операции (`BUF_OK` или `BUFFER_OVERFLOW`). Непосредственную передачу не запускает.

---

**`void poll()`**

**Описание:** Запускает передачу следующего пакета из локальной очереди, если радиомодуль свободен.

**Логика:** Выполняется только в состоянии `RX_ACTIVE` при непустом `module_tx_buffer_`. Извлекает слот, переводит модуль в `TX_ACTIVE` и вызывает `module_->startTransmit(slot.packet, slot.len)`. При ошибке запуска передачи возвращает `RX_ACTIVE` и пытается перезапустить приём; при неудаче устанавливает `PHY_ERROR`.

---

**`int readPacket(RingSlot* packet)`**

**Описание:** Считывает принятый пакет из радиомодуля в переданный `RingSlot`.

**Логика:** Работает только в состоянии `RX_DONE` (иначе `RADIOLIB_ERR_INVALID_STATE`). Записывает длину пакета в `packet->len`, читает данные через `readData()`, переводит состояние в `RX_ACTIVE` и вызывает `startReceive()`. При ошибке перезапуска приёма устанавливает `PHY_ERROR` и возвращает её код; иначе возвращает статус чтения.

---

**`int checkDoneTX()`**

**Описание:** Завершает оконченную передачу и возвращает модуль в режим приёма.

**Логика:** Выполняется только в состоянии `TX_DONE`. Вызывает `finishTransmit()`, затем переводит состояние в `RX_ACTIVE` и вызывает `startReceive()`. При ошибке на любом этапе переводит модуль в `PHY_ERROR` и возвращает код ошибки.

---

**`void moduleINT(void)`**

**Описание:** Обрабатывает прерывание конкретного модуля.

**Логика:** Переключает `RX_ACTIVE` в `RX_DONE` и `TX_ACTIVE` в `TX_DONE`. В остальных состояниях игнорируется.

---

**`bool canAcceptPacket() const`**

**Описание:** Проверяет наличие свободного места в локальном TX-буфере модуля.

**Логика:** Возвращает `true`, если `module_tx_buffer_.getPackCount() < 4`.

---

**`bool hasPacket() const`**

**Описание:** Проверяет наличие принятого пакета, ожидающего чтения.

---

**`float getRSSI()` / `float getSNR()`**

**Описание:** Возвращают RSSI и SNR последнего принятого пакета.

---

**`int setSyncWord(uint8_t word)` / `int getSF() const` / `float getfreq() const`**

**Описание:** Изменяют синхрослово или возвращают сохранённые параметры `SF_` и `freq_`.

## Обработка ошибок

При сбоях `finishTransmit()` или `startReceive()` модуль переводится в `PHY_ERROR`. Ошибка одиночного `startTransmit()` не переводит модуль в `PHY_ERROR`, если после неё удалось успешно вернуться в `RX_ACTIVE`. Внешний код может отслеживать неисправные модули через возвращаемое значение `checkDoneTX()` или `PhysIface::processDoneTX()`.
