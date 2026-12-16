#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "timers.h"

/* ---------- RCC ---------- */
#define RCC_AHB1ENR   (*(volatile uint32_t*)0x40023830U)
#define RCC_APB1ENR   (*(volatile uint32_t*)0x40023840U)

/* ---------- RCC (APB2) ---------- */
#define RCC_APB2ENR     (*(volatile uint32_t*)0x40023844U)

/* ---------- SYSCFG ---------- */
#define SYSCFG_EXTICR4  (*(volatile uint32_t*)0x40013814U)

/* ---------- EXTI ---------- */
#define EXTI_IMR        (*(volatile uint32_t*)0x40013C00U)
#define EXTI_FTSR       (*(volatile uint32_t*)0x40013C0CU)
#define EXTI_PR         (*(volatile uint32_t*)0x40013C14U)

/* ---------- NVIC ---------- */
#define NVIC_ISER1      (*(volatile uint32_t*)0xE000E104U)
#define NVIC_IPR40      (*(volatile uint8_t*) 0xE000E428U)   // байт приоритета прерывания 40

/* ---------- GPIOA: LED (PA5), USART2 TX (PA2) ---------- */
#define GPIOA_MODER   (*(volatile uint32_t*)0x40020000U)
#define GPIOA_ODR     (*(volatile uint32_t*)0x40020014U)
#define GPIOA_AFRL    (*(volatile uint32_t*)0x40020020U)

/* ---------- GPIOB: I2C1 (PB8 = SCL, PB9 = SDA) ---------- */
#define GPIOB_MODER   (*(volatile uint32_t*)0x40020400U)
#define GPIOB_OTYPER  (*(volatile uint32_t*)0x40020404U)
#define GPIOB_PUPDR   (*(volatile uint32_t*)0x4002040CU)
#define GPIOB_ODR     (*(volatile uint32_t*)0x40020414U)
#define GPIOB_AFRH    (*(volatile uint32_t*)0x40020424U)

/* ---------- USART2 ---------- */
#define USART2_SR     (*(volatile uint32_t*)0x40004400U)
#define USART2_DR     (*(volatile uint32_t*)0x40004404U)
#define USART2_BRR    (*(volatile uint32_t*)0x40004408U)
#define USART2_CR1    (*(volatile uint32_t*)0x4000440CU)

/* ---------- I2C1 ---------- */
#define I2C1_CR1      (*(volatile uint32_t*)0x40005400U)
#define I2C1_CR2      (*(volatile uint32_t*)0x40005404U)
#define I2C1_DR       (*(volatile uint32_t*)0x40005410U)
#define I2C1_SR1      (*(volatile uint32_t*)0x40005414U)
#define I2C1_SR2      (*(volatile uint32_t*)0x40005418U)
#define I2C1_CCR      (*(volatile uint32_t*)0x4000541CU)
#define I2C1_TRISE    (*(volatile uint32_t*)0x40005420U)

// IWDG

#define IWDG_KR (*(volatile uint32_t*)0x40003000U)
#define IWDG_PR (*(volatile uint32_t*)0x40003004U)
#define IWDG_RLR (*(volatile uint32_t*)0x40003008U)
#define IWDG_SR (*(volatile uint32_t*)0x4000300CU)
#define DBGMCU_APB1_FZ (*(volatile uint32_t*)0xE0042008U)

//
#define RCC_CSR (*(volatile uint32_t*)0x40023874U)

#define I2C_TIMEOUT   100000U   // сколько раз проверять флаг, прежде чем сдаться

/* ---------- MPU6050 ---------- */
#define MPU_ADDR        0x68U   // адрес датчика
#define WHO_AM_I_REG    0x75U   // «кто ты»
#define PWR_MGMT_1_REG  0x6BU   // управление питанием

#define ACCEL_XOUT_H    0x3BU
#define ACCEL_XOUT_L    0x3CU
#define ACCEL_YOUT_H    0x3DU
#define ACCEL_YOUT_L    0x3EU
#define ACCEL_ZOUT_H    0x3FU
#define ACCEL_ZOUT_L    0x40U

#define GYRO_XOUT_H     0x43U
#define GYRO_XOUT_L     0x44U
#define GYRO_YOUT_H     0x45U
#define GYRO_YOUT_L     0x46U
#define GYRO_ZOUT_H     0x47U
#define GYRO_ZOUT_L     0x48U

/* ---------- данные и очередь ---------- */
typedef struct {
	uint32_t t;
	int16_t ax;
	int16_t ay;
	int16_t az;
} sample_t;

QueueHandle_t q_data;
SemaphoreHandle_t s_data;
SemaphoreHandle_t btn_sem;
TimerHandle_t led_timer;
TimerHandle_t sensor_wd;

volatile uint32_t i2c_errors = 0;   // сколько раз I2C сбоил
const char *reset_cause = "UNKNOWN";
volatile uint32_t sensor_lost = 0;
volatile uint32_t idle_count = 0;   // сколько раз крутилась задача Idle
volatile uint32_t sensor_beat = 0;
volatile uint32_t freeze_sensor = 0;

/* ---------- ожидания с тайм-аутом ---------- */

// ждать, пока бит в SR1 станет 1
int i2c_wait(uint32_t bit) {
	uint32_t t = I2C_TIMEOUT;
	while ((I2C1_SR1 & (1U << bit)) == 0) {
		--t;
		if (t == 0) {
			return -1;
		}
	}
	return 0;
}

// ждать, пока STOP (CR1 бит 9) сбросится в 0
int i2c_wait_stop(void) {
	uint32_t t = I2C_TIMEOUT;
	while ((I2C1_CR1 & (1U << 9)) != 0) {
		--t;
		if (t == 0) {
			return -1;
		}
	}
	return 0;
}

/* ---------- чтение одного регистра ---------- */
int i2c_read_reg(uint8_t dev, uint8_t reg, uint8_t *out) {
	// 1. START
	I2C1_CR1 |= (1U << 8);
	if (i2c_wait(0) != 0) {        // ждать SB
		return -1;
	}

	// 2. адрес + запись
	I2C1_DR = (dev << 1);
	if (i2c_wait(1) != 0) {        // ждать ADDR
		return -1;
	}
	(void) I2C1_SR1;               // сброс ADDR
	(void) I2C1_SR2;

	// 3. номер регистра
	if (i2c_wait(7) != 0) {        // ждать TxE
		return -1;
	}
	I2C1_DR = reg;
	if (i2c_wait(2) != 0) {        // ждать BTF
		return -1;
	}

	// 4. повторный START
	I2C1_CR1 |= (1U << 8);
	if (i2c_wait(0) != 0) {        // ждать SB
		return -1;
	}

	// 5. адрес + чтение
	I2C1_DR = (dev << 1) | 1U;
	if (i2c_wait(1) != 0) {        // ждать ADDR
		return -1;
	}

	// 6. принять 1 байт
	I2C1_CR1 &= ~(1U << 10);       // ACK = 0 (NACK)
	(void) I2C1_SR1;               // сброс ADDR
	(void) I2C1_SR2;
	I2C1_CR1 |= (1U << 9);         // STOP
	if (i2c_wait(6) != 0) {        // ждать RxNE
		return -1;
	}

	*out = (uint8_t) I2C1_DR;      // забрать байт

	if (i2c_wait_stop() != 0) {    // ждать STOP с тайм-аутом
		return -1;
	}
	return 0;                      // успех
}

/* ---------- запись одного регистра ---------- */
int i2c_write_reg(uint8_t dev, uint8_t reg, uint8_t val) {
	// 1. START
	I2C1_CR1 |= (1U << 8);
	if (i2c_wait(0) != 0) {        // SB
		return -1;
	}

	// 2. адрес + запись
	I2C1_DR = (dev << 1);
	if (i2c_wait(1) != 0) {        // ADDR
		return -1;
	}
	(void) I2C1_SR1;
	(void) I2C1_SR2;

	// 3. номер регистра
	if (i2c_wait(7) != 0) {        // TxE
		return -1;
	}
	I2C1_DR = reg;

	// 4. значение
	if (i2c_wait(7) != 0) {        // TxE
		return -1;
	}
	I2C1_DR = val;
	if (i2c_wait(2) != 0) {        // BTF: всё дошло
		return -1;
	}

	// 5. STOP
	I2C1_CR1 |= (1U << 9);
	if (i2c_wait_stop() != 0) {    // ждать STOP с тайм-аутом
		return -1;
	}
	return 0;                      // успех
}

/* ---------- настройка I2C1 ---------- */
void i2c_init(void) {
	I2C1_CR2 &= ~(0x3FU << 0);
	I2C1_CR2 |= (16U << 0);        // FREQ = 16 МГц

	I2C1_CCR &= ~(0xFFFU << 0);
	I2C1_CCR |= (80U << 0);        // 100 кГц

	I2C1_TRISE &= ~(0x3FU << 0);
	I2C1_TRISE |= (17U << 0);      // TRISE = 17

	I2C1_CR1 |= (1U << 0);         // PE: включить I2C1
}

// короткая пауза для ручного «дёргания» SCL
void delay_short(void) {
	for (volatile uint32_t d = 0; d < 100U; d++) {
	}
}

// освободить шину, если датчик «держит» SDA
void i2c_bus_clear(void) {
	// PB8, PB9 → обычный выход (open-drain уже включён)
	GPIOB_ODR |= (1U << 8) | (1U << 9);        // отпустить обе линии
	GPIOB_MODER &= ~((3U << 16) | (3U << 18));
	GPIOB_MODER |= ((1U << 16) | (1U << 18));  // 01 = выход

	// 9 тактов SCL: датчик дотолкает свой байт и отпустит SDA
	for (uint32_t i = 0; i < 9U; i++) {
		GPIOB_ODR &= ~(1U << 8);   // SCL = 0
		delay_short();
		GPIOB_ODR |= (1U << 8);    // SCL = 1
		delay_short();
	}

	// STOP вручную: SDA 0 → 1, пока SCL = 1
	GPIOB_ODR &= ~(1U << 9);
	delay_short();
	GPIOB_ODR |= (1U << 9);
	delay_short();

	// вернуть ножки блоку I2C1 (AF)
	GPIOB_MODER &= ~((3U << 16) | (3U << 18));
	GPIOB_MODER |= ((2U << 16) | (2U << 18));
}

// восстановление после сбоя
void i2c_recover(void) {
	i2c_bus_clear();                 // освободить линии
	I2C1_CR1 |= (1U << 15);          // SWRST = 1: сбросить I2C1
	I2C1_CR1 &= ~(1U << 15);         // SWRST = 0: отпустить сброс
	i2c_init();                      // настройки стёрлись, записать заново
	(void) i2c_write_reg(MPU_ADDR, PWR_MGMT_1_REG, 0x00U); // снова разбудить датчик
}

/* ---------- UART ---------- */
void uart_send_char(char c) {
	while ((USART2_SR & (1U << 7)) == 0) {
	}
	USART2_DR = c;
}

void uart_send_string(const char *s) {
	while (*s != '\0') {
		uart_send_char(*s);
		s++;
	}
}

void uart_send_int(int32_t n) {
	if (n < 0) {
		uart_send_char('-');
		n = -n;
	}

	if (n == 0) {
		uart_send_char('0');
		return;
	}

	char buf[10];
	uint32_t i = 0;

	while (n > 0) {
		buf[i] = '0' + (n % 10);   // последняя цифра → символ
		n = n / 10;                // отрезать последнюю цифру
		i++;
	}

	while (i > 0) {
		i--;                       // сначала шаг назад
		uart_send_char(buf[i]);    // потом отправить
	}
}

/* ---------- задачи ---------- */
void task_sensor(void *arg) {
	(void) arg;
	TickType_t last = (xTaskGetTickCount());
	sample_t s;
	for (;;) {
		if (freeze_sensor == 1) {
			vTaskSuspend(NULL);
		}
		s.t = (xTaskGetTickCount());

		uint32_t ok = 1;
		uint8_t xh = 0;
		uint8_t xl = 0;
		if (i2c_read_reg(MPU_ADDR, ACCEL_XOUT_H, &xh) == 0
				&& i2c_read_reg(MPU_ADDR, ACCEL_XOUT_L, &xl) == 0) {
			s.ax = (int16_t) ((xh << 8) | xl);
		} else {
			ok = 0;
			i2c_errors++;
			i2c_recover();
		}
		if (ok == 1) {
			uint8_t yh = 0;
			uint8_t yl = 0;
			if (i2c_read_reg(MPU_ADDR, ACCEL_YOUT_H, &yh) == 0
					&& i2c_read_reg(MPU_ADDR, ACCEL_YOUT_L, &yl) == 0) {
				s.ay = (int16_t) ((yh << 8) | yl);
			} else {
				ok = 0;
				i2c_errors++;
				i2c_recover();
			}
		}

		if (ok == 1) {
			uint8_t zh = 0;
			uint8_t zl = 0;
			if (i2c_read_reg(MPU_ADDR, ACCEL_ZOUT_H, &zh) == 0
					&& i2c_read_reg(MPU_ADDR, ACCEL_ZOUT_L, &zl) == 0) {
				s.az = (int16_t) ((zh << 8) | zl);
			} else {
				ok = 0;
				i2c_errors++;
				i2c_recover();
			}
		}

		if (ok == 1 && s.ax == 0 && s.ay == 0 && s.az == 0) {
			ok = 0;
			i2c_errors++;
			i2c_recover();
		}

		if (ok == 1) {
			xTimerReset(sensor_wd, 0);
			sensor_lost = 0;
			xQueueSend(q_data, &s, 0);
		} else {
			vTaskDelay(pdMS_TO_TICKS(200)); // сбой: отдохнуть 200 мс, дать поработать другим
			last = xTaskGetTickCount(); // начать расписание заново
		}
		sensor_beat++;
		vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
	}
}

void task_consumer(void *arg) {
	(void) arg;
	sample_t r;
	for (;;) {
		xQueueReceive(q_data, &r, portMAX_DELAY);
		xSemaphoreTake(s_data, portMAX_DELAY);
		uart_send_string("t=");
		uart_send_int((int32_t) r.t);
		uart_send_string(" ax=");
		uart_send_int(r.ax);
		uart_send_string(" ay=");
		uart_send_int(r.ay);
		uart_send_string(" az=");
		uart_send_int(r.az);
		uart_send_string(" err=");
		uart_send_int((int32_t) i2c_errors);
		uart_send_string("\r\n");
		xSemaphoreGive(s_data);
	}
}

void task_health(void *arg) {
	(void) arg;
	uint32_t idle_prev = 0;             // idle_count на момент прошлого доклада
	uint32_t beat_prev = 0;
	for (;;) {
		uint32_t idle_now = idle_count;              // снимок счётчика
		xSemaphoreTake(s_data, portMAX_DELAY);
		if (sensor_lost == 1) {
			uart_send_string("\033[31m");            // красный
			uart_send_string("### SENSOR LOST ###");
		} else {
			uart_send_string("\033[32m");            // зелёный
			uart_send_string("### HEALTH OK ###  ");
		}
		uart_send_string("  err=");
		uart_send_int((int32_t) i2c_errors);  // всего сбоев с момента включения
		uart_send_string("  idle=");
		uart_send_int((int32_t) (idle_now - idle_prev)); // пробуждений Idle за 0.3 с
		uart_send_string("\033[0m"); // сброс цвета
		uart_send_string("  rst=");
		uart_send_string(reset_cause);
		uart_send_string("\r\n");
		xSemaphoreGive(s_data);
		idle_prev = idle_now;
		vTaskDelay(pdMS_TO_TICKS(300));
		uint32_t beat_now = sensor_beat;
		if (beat_now != beat_prev) {
			IWDG_KR = 0xAAAA;
		}
		beat_prev = beat_now;
	}
}

void task_button(void *arg) {
	(void) arg;
	for (;;) {
		xSemaphoreTake(btn_sem, portMAX_DELAY);
		xSemaphoreTake(s_data, portMAX_DELAY);
		uart_send_string("\033[33m");                // жёлтый
		uart_send_string("### BUTTON ###\r\n");
		uart_send_string("\033[0m");     // сброс
		uart_send_string("\033[33m");                // жёлтый
		uart_send_string("### FREEZE SENSOR ###\r\n");
		uart_send_string("\033[0m");     // сброс
		freeze_sensor = 1;
		xSemaphoreGive(s_data);
	}
}

void EXTI15_10_IRQHandler(void) {

	EXTI_PR = (1U << 13);
	BaseType_t woken = pdFALSE;
	xSemaphoreGiveFromISR(btn_sem, &woken);
	portYIELD_FROM_ISR(woken);
}

void led_timer_cb(TimerHandle_t t) {
	(void) t;
	GPIOA_ODR ^= (1U << 5);
}

void sensor_wd_cb(TimerHandle_t t) {
	(void) t;
	sensor_lost = 1;
}

void vApplicationIdleHook(void) {
	// спать до любого прерывания
	idle_count++;
}

int main(void) {
	/* ---- такты ---- */
	RCC_AHB1ENR |= (1U << 0);        // GPIOA
	RCC_AHB1ENR |= (1U << 1);        // GPIOB
	RCC_APB1ENR |= (1U << 17);       // USART2
	RCC_APB1ENR |= (1U << 21);       // I2C1
	RCC_AHB1ENR |= (1U << 2); // GPIOC
	RCC_APB2ENR |= (1U << 14); // SYSCFG

	/* ---- EXTI13 ---- */

	SYSCFG_EXTICR4 &= ~(0xFU << 4);
	SYSCFG_EXTICR4 |= (2U << 4);

	EXTI_IMR |= (1U << 13);
	EXTI_FTSR |= (1U << 13);

	/* ---- NVIC ---- */

	btn_sem = xSemaphoreCreateBinary();
	NVIC_IPR40 = 0x60U;
	NVIC_ISER1 |= (1U << 8);   // прерывание 40 = EXTI15_10

	/* ---- LED PA5 ---- */
	GPIOA_MODER &= ~(3U << 10);
	GPIOA_MODER |= (1U << 10);       // 01 = выход

	/* ---- USART2 TX: PA2 ---- */
	GPIOA_MODER &= ~(3U << 4);
	GPIOA_MODER |= (2U << 4);        // 10 = AF
	GPIOA_AFRL &= ~(0xFU << 8);
	GPIOA_AFRL |= (7U << 8);         // AF7 = USART2
	USART2_BRR = 139U;               // 115200 бод
	USART2_CR1 |= (1U << 3);         // TE: передатчик
	USART2_CR1 |= (1U << 13);        // UE: включить USART2

	/* ---- I2C1: PB8 = SCL, PB9 = SDA ---- */
	GPIOB_MODER &= ~(3U << 16);
	GPIOB_MODER |= (2U << 16);       // PB8 → AF
	GPIOB_MODER &= ~(3U << 18);
	GPIOB_MODER |= (2U << 18);       // PB9 → AF
	GPIOB_OTYPER |= (1U << 8);       // PB8 open-drain
	GPIOB_OTYPER |= (1U << 9);       // PB9 open-drain
	GPIOB_PUPDR &= ~(3U << 16);
	GPIOB_PUPDR |= (1U << 16);       // PB8 pull-up
	GPIOB_PUPDR &= ~(3U << 18);
	GPIOB_PUPDR |= (1U << 18);       // PB9 pull-up
	GPIOB_AFRH &= ~(0xFU << 0);
	GPIOB_AFRH |= (4U << 0);         // PB8 = I2C1_SCL
	GPIOB_AFRH &= ~(0xFU << 4);
	GPIOB_AFRH |= (4U << 4);         // PB9 = I2C1_SDA

	i2c_init();

	/* ---- разбудить датчик (до планировщика) ---- */
	if (i2c_write_reg(MPU_ADDR, PWR_MGMT_1_REG, 0x00U) != 0) {
		i2c_errors++;
	}

	uart_send_string("rtos_mpu ready\r\n");

	uint32_t csr = RCC_CSR;

	uart_send_string("reset: ");
	if ((csr & (1U << 29)) != 0) {          // IWDG — сторож
		uart_send_string("\033[31m");       // красный
		uart_send_string("IWDG");
		reset_cause = "IWDG";
		uart_send_string("\033[0m");        // сброс цвета
	} else if ((csr & (1U << 28)) != 0) {   // программный сброс
		uart_send_string("SOFTWARE");
		reset_cause = "SOFTWARE";
	} else if ((csr & (1U << 27)) != 0) {   // включение питания
		uart_send_string("POWER ON");
		reset_cause = "POWER ON";
	} else if ((csr & (1U << 26)) != 0) {   // чёрная кнопка RESET
		uart_send_string("PIN");
		reset_cause = "PIN";
	} else {
		uart_send_string("UNKNOWN");
	}
	uart_send_string("\r\n");

	RCC_CSR |= (1U << 24);

	/* ---- очередь и задачи ---- */
	q_data = xQueueCreate(5, sizeof(sample_t));
	s_data = xSemaphoreCreateMutex();
	led_timer = xTimerCreate("led", pdMS_TO_TICKS(500), pdTRUE, NULL,
			led_timer_cb);
	sensor_wd = xTimerCreate("sensor_wd", pdMS_TO_TICKS(100), pdFALSE, NULL,
			sensor_wd_cb);

	xTaskCreate(task_sensor, "sensor", configMINIMAL_STACK_SIZE * 2, NULL, 3,
	NULL);
	xTaskCreate(task_consumer, "consumer", configMINIMAL_STACK_SIZE * 2, NULL,
			1, NULL);
	xTaskCreate(task_health, "health", configMINIMAL_STACK_SIZE * 2, NULL, 2,
	NULL);
	xTaskCreate(task_button, "button", configMINIMAL_STACK_SIZE * 2, NULL, 2,
	NULL);
	xTimerStart(led_timer, 0);
	xTimerStart(sensor_wd, 0);

	/* ---- IWDG: аппаратный сторож ~1 с ---- */
	DBGMCU_APB1_FZ |= (1U << 12);   // заморозка при паузе отладчика
	IWDG_KR = 0xCCCC;              // открыть PR и RLR
	IWDG_KR = 0x5555;
	IWDG_PR = 3;                    // /32 → 1 отсчёт = 1 мс
	IWDG_RLR = 999;                 // ~1000 мс
	while (IWDG_SR != 0) {          // ждать, пока значения запишутся
	}
	IWDG_KR = 0xAAAA;               // первый пинок

	vTaskStartScheduler();

	while (1) {
	}
}
