#ifdef USE_SX1302 // the dependency finder also builds this library for boards without the module or an HSPI bus
#include "wm1302_platform.h"
#include "wm1302_board.h"
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <string.h>
#include <sys/time.h>
extern "C" {
#include "loragw_i2c.h"
}
// Dedicated HSPI bus, no display/SD clients allowed on these pins.
static SPIClass bus(HSPI);
static TwoWire &sensor = Wire;
static SemaphoreHandle_t mutex;
static bool started;
extern "C" int wm_platform_begin()
{
    if (started)
        return 0;
    mutex = xSemaphoreCreateMutex();
    if (!mutex)
        return -1;
    pinMode(WM1302_CS, OUTPUT);
    digitalWrite(WM1302_CS, HIGH);
    pinMode(WM1302_AUX_CS, OUTPUT);
    digitalWrite(WM1302_AUX_CS, HIGH);
    bus.begin(WM1302_SCK, WM1302_MISO, WM1302_MOSI, -1); // CS is driven by hand, for both chips
    // The I2C bus only carries the optional temperature sensor, so the radio runs without it.
    if (sensor.begin(WM1302_SDA, WM1302_SCL, 100000))
        sensor.setTimeOut(50);
    started = true;
    return 0;
}
extern "C" void wm_reset()
{
    pinMode(WM1302_RESET, OUTPUT);
    digitalWrite(WM1302_RESET, LOW);
    delay(100);
    digitalWrite(WM1302_RESET, HIGH);
    delay(100);
    digitalWrite(WM1302_RESET, LOW);
    delay(100);
}
// One hardware FIFO load. Inside a transaction transferBytes() reads whole 32-bit words, hence the alignment.
struct alignas(4) SpiFrame {
    uint8_t b[64];
};
extern "C" int wm_transfer(const uint8_t *h, size_t hn, const uint8_t *tx, uint8_t *rx, size_t n)
{
    if (!started || !h || hn > 4 || n > 1024 || (!tx && !rx) || xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE)
        return -1;
    SpiFrame f;
    memcpy(f.b, h, hn);
    bus.beginTransaction(SPISettings(WM1302_SPI_HZ, MSBFIRST, SPI_MODE0));
    digitalWrite(WM1302_CS, LOW);
    size_t used = hn, off = 0;
    do {
        size_t k = n - off;
        if (k > sizeof(f.b) - used)
            k = sizeof(f.b) - used;
        if (tx)
            memcpy(f.b + used, tx + off, k);
        else
            memset(f.b + used, 0, k);
        bus.transferBytes(f.b, rx ? f.b : nullptr, used + k);
        if (rx)
            memcpy(rx + off, f.b + used, k);
        off += k;
        used = 0;
    } while (off < n);
    digitalWrite(WM1302_CS, HIGH);
    bus.endTransaction();
    xSemaphoreGive(mutex);
    return 0;
}
extern "C" void wm_wait_us(unsigned long us)
{
    int64_t end = esp_timer_get_time() + us;
    if (us >= 2000)
        vTaskDelay(pdMS_TO_TICKS(us / 1000 - 1));
    while (esp_timer_get_time() < end)
        delayMicroseconds(1);
}
static bool auxReady()
{
    delayMicroseconds(1); // BUSY rises up to 600 ns after CS
    const int64_t begin = esp_timer_get_time();
    while (digitalRead(WM1302_AUX_BUSY)) {
        const int64_t waited = esp_timer_get_time() - begin;
        if (waited >= 100000)
            return false;
        // Ordinary commands take microseconds; only calibration and mode changes are worth a scheduler tick
        if (waited < 200)
            delayMicroseconds(2);
        else
            delay(1);
    }
    return true;
}
extern "C" int wm_aux_reset()
{
    if (!started)
        return -1;
    pinMode(WM1302_AUX_BUSY, INPUT_PULLUP);
    pinMode(WM1302_AUX_RESET, OUTPUT);
    digitalWrite(WM1302_AUX_RESET, LOW);
    delay(1);
    digitalWrite(WM1302_AUX_RESET, HIGH);
    delay(10);
    return auxReady() ? 0 : -1;
}
static void auxExchange(SpiFrame &f, size_t n)
{
    bus.beginTransaction(SPISettings(WM1302_SPI_HZ, MSBFIRST, SPI_MODE0));
    digitalWrite(WM1302_AUX_CS, LOW);
    bus.transferBytes(f.b, f.b, n);
    digitalWrite(WM1302_AUX_CS, HIGH);
    bus.endTransaction();
}
extern "C" int wm_aux_command(uint8_t op, const uint8_t *tx, size_t tn, uint8_t *rx, size_t rn)
{
    if (!started || tn > 16 || rn > 16 || (tn && !tx) || (rn && !rx) || xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE)
        return -1;
    int result = -1;
    if (auxReady()) {
        // op, parameters, then for a read: status byte and data
        SpiFrame f = {};
        f.b[0] = op;
        if (tn)
            memcpy(f.b + 1, tx, tn);
        auxExchange(f, 1 + tn + (rn ? 1 + rn : 0));
        if (rn) {
            if (op == 0xc0)
                rx[0] = f.b[1 + tn];
            else
                memcpy(rx, f.b + 2 + tn, rn);
        }
        if (auxReady()) {
            f = {};
            f.b[0] = 0xc0;
            auxExchange(f, 2);
            const uint8_t status = f.b[1];
            const unsigned code = (status >> 1) & 7;
            if (status != 0 && status != 255 && code != 3 && code != 4 && code != 5)
                result = 0;
        }
    }
    xSemaphoreGive(mutex);
    return result;
}
extern "C" int wm_aux_irq(uint16_t *flags)
{
    if (!started || !flags || xSemaphoreTake(mutex, pdMS_TO_TICKS(1000)) != pdTRUE)
        return -1;
    int result = -1;
    if (auxReady()) {
        SpiFrame f = {};
        f.b[0] = 0x12;
        auxExchange(f, 4);
        // The status byte in the same exchange proves both that the chip answers and that it is still receiving
        if (f.b[1] != 0xff && ((f.b[1] >> 4) & 7) == 5) {
            *flags = (uint16_t)f.b[2] << 8 | f.b[3];
            result = 0;
        }
    }
    xSemaphoreGive(mutex);
    return result;
}
extern "C" void wm_wait_ms(unsigned long ms)
{
    int64_t end = esp_timer_get_time() + (int64_t)ms * 1000;
    if (ms)
        vTaskDelay((ms + portTICK_PERIOD_MS - 1) / portTICK_PERIOD_MS);
    while (esp_timer_get_time() < end)
        delayMicroseconds(1);
}
extern "C" int wm_monotonic_time(timeval *tv)
{
    int64_t t = esp_timer_get_time();
    tv->tv_sec = t / 1000000;
    tv->tv_usec = t % 1000000;
    return 0;
}
extern "C" int i2c_linuxdev_open(const char *, uint8_t a, int *fd)
{
    if (!started || !fd)
        return -1;
    *fd = a;
    return 0;
}
extern "C" int i2c_linuxdev_close(int)
{
    return 0;
}
extern "C" int i2c_linuxdev_read(int fd, uint8_t a, uint8_t r, uint8_t *d)
{
    if (!started || fd != a || !d)
        return -1;
    sensor.beginTransmission(a);
    sensor.write(r);
    if (sensor.endTransmission(false) != 0 || sensor.requestFrom(a, (uint8_t)1) != (uint8_t)1)
        return -1;
    *d = sensor.read();
    return 0;
}
extern "C" int i2c_linuxdev_write_buffer(int fd, uint8_t a, uint8_t *b, uint8_t n)
{
    if (!started || fd != a || !b || !n)
        return -1;
    sensor.beginTransmission(a);
    if (sensor.write(b, n) != n) {
        sensor.endTransmission();
        return -1;
    }
    return sensor.endTransmission() == 0 ? 0 : -1;
}
extern "C" int i2c_linuxdev_write(int fd, uint8_t a, uint8_t r, uint8_t d)
{
    uint8_t b[] = {r, d};
    return i2c_linuxdev_write_buffer(fd, a, b, 2);
}
#endif
