// PICO_TA612C_CH340
// RP2040 (Pico) as USB host for TASI TA612C (4-ch thermocouple thermometer, CH340 inside).
// TA612C binary protocol is translated to SCPI on the native USB CDC (Serial).
//
// Board:   Raspberry Pi Pico or Waveshare RP2040-Zero (arduino-pico core by Earle Philhower)
// Tools:   USB Stack -> "Adafruit TinyUSB"
//          CPU Speed -> 120 MHz or 240 MHz (required by PIO-USB)
// Libs:    Adafruit TinyUSB Library, Pico PIO USB, Bit_SCPI_parser
//
// Wiring (host port, PIO-USB):
//   GPIO11 -> D+ (via 22..33R, 27R used), GPIO10 -> D- (same value), GND -> GND
//   VBUS   -> 5 V for the instrument (Pico VBUS pin when powered from PC USB)
//
// Architecture:
//   core0: SCPI on Serial (reads shared measurement data)
//   core1: TinyUSB host stack + TA612C protocol (writes shared measurement data)
//
// SCPI commands:
//   *IDN?
//   *HLP?                         list of supported commands
//   MEASure[:TEMPerature]? [ch]   all 4 channels comma separated, or one channel 1..4
//   READ? [ch], FETCh? [ch]       same as MEASure?
//   SYSTem:CONNected?             1 = fresh data from instrument, 0 = not
//   SYSTem:ERRor?                 last error, then 0,"No error"
//   DATA:DOWNload                 start download of logged records into Pico RAM
//   DATA:STATe?                   IDLE | BUSY | DONE | ERROR
//   DATA:COUNt?                   number of downloaded records
//   DATA:DOWNload?                download, wait until finished and print all records
//   DATA:READ? [start[,count]]    records as lines n,ch1,ch2,ch3,ch4 (n and start are 1-based)
//   AUTO:PERiod <ms>              auto output of ch1..ch4 every <ms>, 0 = off (100..3600000)
//   AUTO:PERiod?                  current auto output period
//   SYSTem:SAVe                   save settings to flash (loaded automatically at power-up)
//   SYSTem:PRESet                 restore default settings (not saved until SYSTem:SAVe)
//   DATA:RAW?                     raw bytes of the last download as hex, 16 bytes per line
//   SYSTem:BRIDge                 transparent mode PC <-> instrument (terminal, original SW);
//                                 exit like a modem: 1 s pause, "+++", 1 s pause
//   SYSTem:DTR <0|1>              1 = send to PC only with DTR set (default),
//                                 0 = send also without DTR (programs that do not set it, e.g. QtDMM)
//   SYSTem:DTR?                   current DTR setting
//   SYSTem:RECovery?              USB recovery steps since power-up: soft,hard,uptime_s
// No valid frame for 5 s: CDC re-init (2x), then USB re-enumeration of the instrument.
// Open probe or stale data returns 9.91E+37 (SCPI NaN).
// Real-time values are not updated while a download is running.
//
// Status LED (WS2812, RP2040-Zero GP16), highest priority first:
//   red flash          error (SCPI error, bad frame, download failed)
//   pulsing blue       logged data download running
//   dim cyan           bridge mode (flashes still show traffic)
//   yellow flash       SCPI command received from PC
//   blue flash         valid frame received from instrument
//   dim green          instrument connected, data fresh
//   dim orange         instrument connected, no fresh data
//   blinking red       no instrument on USB host port
// Any combination of CR and LF is accepted as line terminator.

// pio_usb.h must come BEFORE Adafruit_TinyUSB.h (Pico PIO USB library example order),
// TinyUSB config checks __has_include("pio_usb.h") to enable the PIO-USB host driver
#include "pio_usb.h"
#include <Adafruit_TinyUSB.h>
#include "host/hcd.h"                // hcd_event_device_attach() for USB recovery
#include "pico/mutex.h"
#include "pico/util/queue.h"
#include "Bit_scpi_parser.h"
#include "ta612c.h"
#include "status_led.h"
#include <EEPROM.h>

//--------------------------------------------------------------------
// Configuration
//--------------------------------------------------------------------

#define PIN_USB_HOST_DP     11          // D+ on GP11, D- on GP10 (DM = DP - 1, see PIO_USB_PINOUT_DMDP)

#define INST_BAUD           9600        // TA612C: 9600 8N1
#define INST_POLL_MS        500         // real-time request period
#define INST_STALE_MS       3000        // data older than this is invalid
#define INST_START_DELAY_MS 200         // delay after mount before first command
#define INST_RECOVER_MS     5000        // no valid frame this long = recovery step
#define INST_RECOVER_SOFT   2           // CDC re-init attempts before USB re-enumeration
#define INST_REATTACH_MS    10000       // no device mounted this long = try enumeration again

#define LED_ENABLED         1           // WS2812 status LED
#define LED_FULL_STATUS     1           // 0 = bring-up test: slow red blink only
#define LED_PIN             16          // RP2040-Zero on-board WS2812
#define LED_GRB             true        // set false if red and green are swapped
#define LED_FLASH_MS        60          // rx / command flash length
#define LED_ERR_MS          200         // error flash length

#define AUTO_MIN_MS         100         // auto output period limits
#define AUTO_MAX_MS         3600000UL

#define SETTINGS_MAGIC      0x54413132UL    // "TA12"
#define SETTINGS_VERSION    1
#define EEPROM_SIZE         256

#define LOG_MAX_RECORDS     6000        // logged records buffer (8 bytes each), TA612C holds 5000
#define LOG_RAW_MAX         53248       // raw bytes of a download (858 frames x 61 B fit)

#define BRIDGE_QUEUE        1024        // inter-core byte queues for bridge mode
#define BRIDGE_GUARD_MS     1000        // silence before and after "+++" to leave bridge mode
#define LOG_QUIET_MS        300         // wait for pending real-time reply before download
#define LOG_START_TIMEOUT   3000        // no logged frame within this time = error
#define LOG_IDLE_MS         1000        // line silent this long = download finished

static const char BRIDGE_VERSION[] = "0.7";
static const char SCPI_NAN[] = "9.91E+37";

//--------------------------------------------------------------------
// Shared data (core1 writes, core0 reads)
//--------------------------------------------------------------------

struct InstData
{
    bool     mounted;
    float    temp[TA612C_CHANNELS];
    bool     valid[TA612C_CHANNELS];
    uint32_t stampMs;                   // millis() of last real-time frame, 0 = none
    uint16_t model;
    uint16_t fwVersion;                 // x100
    uint32_t frames;
    uint32_t badFrames;
};

static InstData instData;
auto_init_mutex(dataMtx);

// Persistent settings record. Must be declared before the first function:
// Arduino IDE inserts auto-generated prototypes there.
struct Settings
{
    uint32_t magic;
    uint16_t version;
    uint8_t  ignoreDtr;                 // 1 = send to PC also without DTR (was reserved, 0 in old records)
    uint8_t  reserved;
    uint32_t autoPeriodMs;              // 0 = auto output off
    uint32_t check;
};

// Logged data download (core1 fills the buffer while BUSY, core0 reads it only when DONE)
enum LogState : uint8_t
{
    LOG_IDLE,
    LOG_BUSY,
    LOG_DONE,
    LOG_ERROR
};

static int16_t logData[LOG_MAX_RECORDS][TA612C_CHANNELS];
static volatile uint32_t logCount = 0;
static volatile uint8_t  logState = LOG_IDLE;
static volatile bool     logRequest = false;
static volatile bool     logOverflow = false;

// Raw bytes of the last download exactly as received (core1 writes while BUSY)
static uint8_t           logRaw[LOG_RAW_MAX];
static volatile uint32_t logRawCount = 0;
static volatile bool     logRawOverflow = false;

// Bridge mode: core0 moves PC bytes, core1 moves instrument bytes (multicore-safe queues)
static volatile bool     bridgeMode = false;
static queue_t           qToInst;
static queue_t           qToPc;

//--------------------------------------------------------------------
// Globals
//--------------------------------------------------------------------

Adafruit_USBH_Host USBHost;
Adafruit_USBH_CDC  SerialHost;
SCPI_Parser        scpi;

StatusLed          statusLed;

// LED event timestamps (millis(), 0 = never), written from both cores
static volatile uint32_t ledRxMs = 0;
static volatile uint32_t ledErrMs = 0;
static volatile uint32_t ledCmdMs = 0;

static inline void ledMark(volatile uint32_t& t)
{
    uint32_t m = millis();
    t = (m == 0) ? 1 : m;
}

static volatile bool     usbMounted = false;
static volatile bool     usbReady = false;      // line coding + DTR/RTS done
static volatile uint32_t usbReadyMs = 0;
static volatile uint32_t usbRecSoft = 0;        // CDC re-init steps since power-up (core1 writes)
static volatile uint32_t usbRecHard = 0;        // re-enumeration steps since power-up (core1 writes)

static char lastError[48] = "";

//--------------------------------------------------------------------
// Persistent settings (EEPROM emulation in flash, core0 only)
//--------------------------------------------------------------------

static Settings settings;

static uint32_t settingsCheck(const Settings& s)
{
    // ignoreDtr = 0 keeps the check of records saved by older versions valid
    return s.magic ^ ((uint32_t)s.version << 16) ^ s.autoPeriodMs ^ ((uint32_t)s.ignoreDtr << 8) ^ 0xA5A5A5A5UL;
}

static void settingsDefault()
{
    settings.magic = SETTINGS_MAGIC;
    settings.version = SETTINGS_VERSION;
    settings.ignoreDtr = 0;
    settings.reserved = 0;
    settings.autoPeriodMs = 0;
    settings.check = settingsCheck(settings);
}

static void settingsLoad()
{
    Settings s;
    EEPROM.begin(EEPROM_SIZE);
    EEPROM.get(0, s);
    if ((s.magic == SETTINGS_MAGIC) && (s.version == SETTINGS_VERSION) && (s.check == settingsCheck(s)))
    {
        settings = s;
    }
    else
    {
        settingsDefault();
    }
}

// Flash write pauses core1 for a few ms (USB host traffic may hiccup)
static bool settingsSave()
{
    settings.check = settingsCheck(settings);
    EEPROM.put(0, settings);
    return EEPROM.commit();
}

//--------------------------------------------------------------------
// PC port: Serial with optional output without DTR
//--------------------------------------------------------------------

// TinyUSB CDC (Adafruit_USBD_CDC) drops all output while the host has DTR off.
// Some programs never set DTR, so with settings.ignoreDtr the output is written
// straight into the CDC FIFO. If nobody reads it, the oldest data is dropped,
// so at most one FIFO of stale lines arrives when the port is opened later.
class HostPort : public Stream
{
public:
    int available() override
    {
        return Serial.available();
    }

    int read() override
    {
        return Serial.read();
    }

    int peek() override
    {
        return Serial.peek();
    }

    void flush() override
    {
        Serial.flush();
    }

    size_t write(uint8_t c) override
    {
        return write(&c, 1);
    }

    size_t write(const uint8_t* buf, size_t n) override
    {
        if ((settings.ignoreDtr == 0) || tud_cdc_n_connected(0))
        {
            return Serial.write(buf, n);
        }
        if (!tud_mounted())
        {
            return n;                   // no PC, nothing to do
        }
        if (tud_cdc_n_write_available(0) < n)
        {
            tud_cdc_n_write_clear(0);   // nobody reads: keep the newest data
        }
        tud_cdc_n_write(0, buf, n);
        tud_cdc_n_write_flush(0);
        return n;
    }

    using Print::write;
};

static HostPort hostPort;

//--------------------------------------------------------------------
// core0 - SCPI
//--------------------------------------------------------------------

static void setError(const char* msg)
{
    strncpy(lastError, msg, sizeof(lastError) - 1);
    lastError[sizeof(lastError) - 1] = 0;
    ledMark(ledErrMs);
}

static void snapshot(InstData& d)
{
    mutex_enter_blocking(&dataMtx);
    d = instData;
    mutex_exit(&dataMtx);
}

static bool isFresh(const InstData& d)
{
    return d.mounted && (d.stampMs != 0) && ((millis() - d.stampMs) < INST_STALE_MS);
}

static void printTemp(Stream& out, const InstData& d, int ch, bool fresh)
{
    if (fresh && d.valid[ch])
    {
        char buf[16];
        snprintf(buf, sizeof(buf), "%.1f", d.temp[ch]);
        out.print(buf);
    }
    else
    {
        out.print(SCPI_NAN);
    }
}

static void cmdIdn(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    InstData d;
    snapshot(d);

    out.print(F("TASI,TA612C,0,"));
    if (d.fwVersion != 0)
    {
        out.print(d.fwVersion / 100);
        out.print('.');
        if ((d.fwVersion % 100) < 10)
        {
            out.print('0');
        }
        out.print(d.fwVersion % 100);
    }
    else
    {
        out.print('?');
    }
    out.print(F("/bridge "));
    out.println(BRIDGE_VERSION);
}

static void printAllTemps(Stream& out, const InstData& d, bool fresh)
{
    for (int i = 0; i < TA612C_CHANNELS; i++)
    {
        if (i > 0)
        {
            out.print(',');
        }
        printTemp(out, d, i, fresh);
    }
    out.println();
}

static void cmdMeasure(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    InstData d;
    snapshot(d);
    bool fresh = isFresh(d);

    if (!fresh)
    {
        setError("-230,\"Data stale or instrument not connected\"");
    }

    if (parameters.Size() > 0)
    {
        int ch = atoi(parameters[0]);
        if ((ch < 1) || (ch > TA612C_CHANNELS))
        {
            setError("-222,\"Data out of range\"");
            out.println(SCPI_NAN);
            return;
        }
        printTemp(out, d, ch - 1, fresh);
        out.println();
        return;
    }

    printAllTemps(out, d, fresh);
}

static void cmdAutoPeriod(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    if (parameters.Size() < 1)
    {
        setError("-109,\"Missing parameter\"");
        return;
    }
    uint32_t p = (uint32_t)strtoul(parameters[0], NULL, 10);
    if ((p != 0) && ((p < AUTO_MIN_MS) || (p > AUTO_MAX_MS)))
    {
        setError("-222,\"Data out of range\"");
        return;
    }
    settings.autoPeriodMs = p;
}

static void cmdAutoPeriodQ(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    out.println(settings.autoPeriodMs);
}

static void cmdSave(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    if ((logState == LOG_BUSY) || logRequest)
    {
        // Flash write would pause core1 and break the running download
        setError("-221,\"Settings conflict, download running\"");
        return;
    }
    if (!settingsSave())
    {
        setError("-320,\"Storage fault\"");
    }
}

static void cmdPreset(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    settingsDefault();
}

static void cmdDtr(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    if (parameters.Size() < 1)
    {
        setError("-109,\"Missing parameter\"");
        return;
    }
    String p = String(parameters[0]);
    p.toUpperCase();
    if ((p == "1") || (p == "ON"))
    {
        settings.ignoreDtr = 0;
    }
    else if ((p == "0") || (p == "OFF"))
    {
        settings.ignoreDtr = 1;
    }
    else
    {
        setError("-224,\"Illegal parameter value\"");
    }
}

static void cmdDtrQ(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    out.println(settings.ignoreDtr ? 0 : 1);
}

static void cmdRecoveryQ(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    out.print(usbRecSoft);
    out.print(',');
    out.print(usbRecHard);
    out.print(',');
    out.println(millis() / 1000);
}

// Periodic auto output of all channels, paused during logged data download
static void autoTask()
{
    static uint32_t tLast = 0;
    uint32_t p = settings.autoPeriodMs;
    if (p == 0)
    {
        return;
    }
    if ((logState == LOG_BUSY) || logRequest)
    {
        return;
    }
    uint32_t now = millis();
    if ((now - tLast) < p)
    {
        return;
    }
    tLast = now;

    InstData d;
    snapshot(d);
    printAllTemps(hostPort, d, isFresh(d));
}

static void cmdConnected(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    InstData d;
    snapshot(d);
    out.println(isFresh(d) ? 1 : 0);
}

static void cmdError(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    if (lastError[0] != 0)
    {
        out.println(lastError);
        lastError[0] = 0;
    }
    else
    {
        out.println(F("0,\"No error\""));
    }
}

static const char* const LOG_STATE_NAMES[] = { "IDLE", "BUSY", "DONE", "ERROR" };

static void cmdDataDownload(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    InstData d;
    snapshot(d);

    if (logState == LOG_BUSY)
    {
        setError("-213,\"Init ignored, download running\"");
        return;
    }
    if (!d.mounted)
    {
        setError("-241,\"Hardware missing\"");
        return;
    }
    logRequest = true;
}

static void cmdDataState(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    uint8_t s = logState;
    if (logRequest)
    {
        s = LOG_BUSY;                   // requested, core1 has not started yet
    }
    out.println(LOG_STATE_NAMES[s]);
}

static void cmdDataCount(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    if (logOverflow)
    {
        setError("-350,\"Queue overflow, log truncated\"");
    }
    out.println((uint32_t)logCount);
}

static void printRaw(Stream& out, int16_t raw)
{
    if (raw == TA612C_RAW_OPEN)
    {
        out.print(SCPI_NAN);
    }
    else
    {
        char buf[16];
        snprintf(buf, sizeof(buf), "%.1f", raw / 10.0f);
        out.print(buf);
    }
}

// Prints records first..first+n-1 (1-based) as lines n,ch1,ch2,ch3,ch4
static void printLogRecords(Stream& out, uint32_t first, uint32_t n)
{
    for (uint32_t r = first - 1; r < (first - 1 + n); r++)
    {
        out.print(r + 1);
        for (int ch = 0; ch < TA612C_CHANNELS; ch++)
        {
            out.print(',');
            printRaw(out, logData[r][ch]);
        }
        out.println();
    }
}

static void ledTask();

// Blocking variant: download, wait for the end of the transfer, print everything
static void cmdDataDownloadQ(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    cmdDataDownload(commands, parameters, out);
    if (!logRequest)
    {
        return;                         // refused (busy or no instrument), error already set
    }

    uint32_t t0 = millis();
    while (logRequest || (logState == LOG_BUSY))
    {
        ledTask();
        delay(5);                       // keeps the USB device stack running
        if (!usbMounted)
        {
            logRequest = false;
            setError("-241,\"Hardware missing\"");
            return;
        }
        if ((millis() - t0) > 600000UL)
        {
            setError("-363,\"Download timeout\"");
            return;
        }
    }

    if (logState != LOG_DONE)
    {
        setError("-240,\"Download failed\"");
        return;
    }
    if (logOverflow)
    {
        setError("-350,\"Queue overflow, log truncated\"");
    }
    if (logCount > 0)
    {
        printLogRecords(out, 1, logCount);
    }
}

static void cmdDataRead(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    if ((logState != LOG_DONE) || logRequest)
    {
        setError("-230,\"No downloaded data\"");
        return;
    }

    uint32_t count = logCount;
    uint32_t first = 1;
    uint32_t n = count;

    if (parameters.Size() > 0)
    {
        first = (uint32_t)atol(parameters[0]);
    }
    if (parameters.Size() > 1)
    {
        n = (uint32_t)atol(parameters[1]);
    }
    if ((first < 1) || (first > count))
    {
        setError("-222,\"Data out of range\"");
        return;
    }
    if (n > (count - first + 1))
    {
        n = count - first + 1;
    }

    printLogRecords(out, first, n);
}

static void cmdDataRaw(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    static const char HEX_DIGITS[] = "0123456789ABCDEF";

    if ((logState != LOG_DONE) || logRequest)
    {
        setError("-230,\"No downloaded data\"");
        return;
    }
    if (logRawOverflow)
    {
        setError("-350,\"Queue overflow, raw data truncated\"");
    }

    uint32_t n = logRawCount;
    char line[16 * 3 + 1];
    for (uint32_t i = 0; i < n; i += 16)
    {
        uint32_t k = 0;
        for (uint32_t j = i; (j < n) && (j < (i + 16)); j++)
        {
            if (k > 0)
            {
                line[k++] = ' ';
            }
            line[k++] = HEX_DIGITS[logRaw[j] >> 4];
            line[k++] = HEX_DIGITS[logRaw[j] & 0x0F];
        }
        line[k] = 0;
        out.println(line);
    }
}

static void cmdBridge(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    InstData d;
    snapshot(d);

    if ((logState == LOG_BUSY) || logRequest)
    {
        setError("-221,\"Settings conflict, download running\"");
        return;
    }
    if (!d.mounted)
    {
        setError("-241,\"Hardware missing\"");
        return;
    }

    uint8_t c;
    while (queue_try_remove(&qToInst, &c))
    {
    }
    while (queue_try_remove(&qToPc, &c))
    {
    }
    out.println(F("BRIDGE (exit: 1 s pause, +++, 1 s pause)"));
    out.flush();
    bridgeMode = true;
}

// Bridge mode, core0 side: PC -> queue, queue -> PC, "+++" escape detection
static void bridgeTask0()
{
    static uint32_t lastPcMs = 0;
    static uint8_t  plusCount = 0;
    uint32_t now = millis();

    while (Serial.available() && !queue_is_full(&qToInst))
    {
        uint8_t c = (uint8_t)Serial.read();
        ledMark(ledCmdMs);
        if ((c == '+') && ((plusCount > 0) || ((now - lastPcMs) >= BRIDGE_GUARD_MS)))
        {
            plusCount++;
        }
        else
        {
            plusCount = 0;
        }
        queue_try_add(&qToInst, &c);
        lastPcMs = now;
    }

    if ((plusCount == 3) && ((now - lastPcMs) >= BRIDGE_GUARD_MS))
    {
        plusCount = 0;
        bridgeMode = false;
        Serial.println(F("SCPI"));
        return;
    }

    uint8_t buf[64];
    uint32_t n = 0;
    while ((n < sizeof(buf)) && queue_try_remove(&qToPc, &buf[n]))
    {
        n++;
    }
    if (n > 0)
    {
        Serial.write(buf, n);
    }
}

static void cmdHelp(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    out.println(F("*IDN?                        identification (TASI,TA612C,0,<fw>/bridge <ver>)"));
    out.println(F("*HLP?                        this help"));
    out.println(F("MEASure[:TEMPerature]? [ch]  temperatures ch1..ch4, or one channel 1..4"));
    out.println(F("READ? [ch], FETCh? [ch]      same as MEASure?"));
    out.println(F("SYSTem:CONNected?            1 = fresh data from instrument, 0 = not"));
    out.println(F("SYSTem:ERRor?                last error, then 0,\"No error\""));
    out.println(F("DATA:DOWNload                start download of logged records"));
    out.println(F("DATA:STATe?                  IDLE | BUSY | DONE | ERROR"));
    out.println(F("DATA:COUNt?                  number of records from the last download"));
    out.println(F("DATA:DOWNload?               download, wait and print all records"));
    out.println(F("DATA:READ? [start[,count]]   records as n,ch1,ch2,ch3,ch4 lines (1-based)"));
    out.println(F("AUTO:PERiod <ms>             auto output every <ms>, 0 = off (100..3600000)"));
    out.println(F("AUTO:PERiod?                 current auto output period"));
    out.println(F("SYSTem:SAVe                  save settings to flash (loaded at power-up)"));
    out.println(F("SYSTem:PRESet                restore defaults (not saved until SYSTem:SAVe)"));
    out.println(F("DATA:RAW?                    raw bytes of the last download, hex"));
    out.println(F("SYSTem:BRIDge                transparent PC <-> instrument, exit: 1 s, +++, 1 s"));
    out.println(F("SYSTem:DTR <0|1>             1 = output only with DTR (default), 0 = also without"));
    out.println(F("SYSTem:DTR?                  current DTR setting"));
    out.println(F("SYSTem:RECovery?             USB recovery steps: soft,hard,uptime_s"));
    out.println(F("Values in degC, open probe or no data = 9.91E+37"));
}

// Parser error handler: unknown command, timeout, buffer overflow
static void scpiErrorHandler(SCPI_C commands, SCPI_P parameters, Stream& out)
{
    switch (scpi.last_error)
    {
        case SCPI_Parser::ErrorCode::UnknownCommand:
            setError("-113,\"Undefined header\"");
            break;
        case SCPI_Parser::ErrorCode::Timeout:
            setError("-363,\"Input buffer timeout\"");
            break;
        case SCPI_Parser::ErrorCode::BufferOverflow:
            setError("-363,\"Input buffer overrun\"");
            // Flush the rest of the too long message
            delay(2);
            while (out.available())
            {
                delay(2);
                out.read();
            }
            break;
        case SCPI_Parser::ErrorCode::NoError:
            break;
    }
    scpi.last_error = SCPI_Parser::ErrorCode::NoError;
}

static bool ledRecent(uint32_t t, uint32_t now, uint32_t duration)
{
    return (t != 0) && ((now - t) < duration);
}

// Status LED state machine, runs on core0 every 20 ms
static void ledTask()
{
#if LED_ENABLED
    static uint32_t tLast = 0;
    uint32_t now = millis();
    if ((now - tLast) < 20)
    {
        return;
    }
    tLast = now;

    InstData d;
    snapshot(d);

    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;

#if !LED_FULL_STATUS
    // Bring-up test: 1 Hz red blink, nothing else
    (void)d;
    r = ((now / 500) & 1) ? 16 : 0;
    statusLed.set(r, g, b);
    return;
#endif

    if (ledRecent(ledErrMs, now, LED_ERR_MS))
    {
        r = 40;
    }
    else if ((logState == LOG_BUSY) || logRequest)
    {
        // Triangle pulse, 1 s period
        uint32_t ph = now % 1000;
        uint32_t lvl = (ph < 500) ? ph : (1000 - ph);
        b = (uint8_t)(4 + (lvl * 36) / 500);
    }
    else if (ledRecent(ledCmdMs, now, LED_FLASH_MS))
    {
        r = 24;
        g = 16;
    }
    else if (ledRecent(ledRxMs, now, LED_FLASH_MS))
    {
        b = 32;
    }
    else if (bridgeMode)
    {
        g = 5;
        b = 5;
    }
    else if (isFresh(d))
    {
        g = 6;
    }
    else if (d.mounted)
    {
        r = 8;
        g = 3;
    }
    else
    {
        r = ((now / 500) & 1) ? 16 : 0;
    }

    statusLed.set(r, g, b);
#endif
}

void setup()
{
    Serial.begin(115200);

    settingsLoad();

    queue_init(&qToInst, 1, BRIDGE_QUEUE);
    queue_init(&qToPc, 1, BRIDGE_QUEUE);

#if LED_ENABLED
    statusLed.begin(LED_PIN, LED_GRB);
#endif

    scpi.SetErrorHandler(&scpiErrorHandler);

    scpi.RegisterCommand(F("*IDN?"), &cmdIdn);
    scpi.RegisterCommand(F("*HLP?"), &cmdHelp);
    scpi.RegisterCommand(F("MEASure?"), &cmdMeasure);
    scpi.RegisterCommand(F("MEASure:TEMPerature?"), &cmdMeasure);
    scpi.RegisterCommand(F("READ?"), &cmdMeasure);
    scpi.RegisterCommand(F("FETCh?"), &cmdMeasure);
    scpi.RegisterCommand(F("SYSTem:CONNected?"), &cmdConnected);
    scpi.RegisterCommand(F("SYSTem:ERRor?"), &cmdError);
    scpi.RegisterCommand(F("DATA:DOWNload"), &cmdDataDownload);
    scpi.RegisterCommand(F("DATA:DOWNload?"), &cmdDataDownloadQ);
    scpi.RegisterCommand(F("DATA:STATe?"), &cmdDataState);
    scpi.RegisterCommand(F("DATA:COUNt?"), &cmdDataCount);
    scpi.RegisterCommand(F("DATA:READ?"), &cmdDataRead);
    scpi.RegisterCommand(F("AUTO:PERiod"), &cmdAutoPeriod);
    scpi.RegisterCommand(F("AUTO:PERiod?"), &cmdAutoPeriodQ);
    scpi.RegisterCommand(F("SYSTem:SAVe"), &cmdSave);
    scpi.RegisterCommand(F("SYSTem:PRESet"), &cmdPreset);
    scpi.RegisterCommand(F("DATA:RAW?"), &cmdDataRaw);
    scpi.RegisterCommand(F("SYSTem:BRIDge"), &cmdBridge);
    scpi.RegisterCommand(F("SYSTem:DTR"), &cmdDtr);
    scpi.RegisterCommand(F("SYSTem:DTR?"), &cmdDtrQ);
    scpi.RegisterCommand(F("SYSTem:RECovery?"), &cmdRecoveryQ);
}

void loop()
{
    if (bridgeMode)
    {
        bridgeTask0();
        ledTask();
        return;
    }

    if (Serial.available())
    {
        ledMark(ledCmdMs);
    }
    scpi.ProcessInput(hostPort, "");    // "" = any combination of CR and LF
    autoTask();
    ledTask();
}

//--------------------------------------------------------------------
// core1 - USB host + TA612C protocol
//--------------------------------------------------------------------

static Ta612cParser parser;
static uint32_t logFrames = 0;          // logged frames received in current download
static uint32_t lastRxMs = 0;           // millis() of last received byte

// Recovery of a stuck instrument link (core1 only)
static uint32_t lastGoodMs = 0;         // millis() of last valid frame, mount or recovery step
static uint8_t  recoverStep = 0;        // soft attempts done since the last valid frame
static uint32_t lastMountedMs = 0;      // millis() when a device was last seen mounted
static uint8_t  cdcIdx = 0;             // CDC index of the instrument
static cdc_line_coding_t lineCoding;

static void lineCodingDone(tuh_xfer_t* xfer);

// Line coding, then DTR + RTS (chained in lineCodingDone), then usbReady
static void cdcConfigure()
{
    usbReady = false;
    lineCoding.bit_rate  = INST_BAUD;
    lineCoding.stop_bits = 0;           // 1 stop bit
    lineCoding.parity    = 0;           // none
    lineCoding.data_bits = 8;
    tuh_cdc_set_line_coding(cdcIdx, &lineCoding, lineCodingDone, cdcIdx);
}

// Called when no valid frame came for INST_RECOVER_MS (instrument mounted)
// or no device was mounted for INST_REATTACH_MS.
static void recoverLink(uint32_t now)
{
    if (usbMounted)
    {
        // Periodic retries without any device are not counted nor flashed
        ledMark(ledErrMs);
    }
    lastGoodMs = now;                   // give each step time to work
    parser = Ta612cParser();

    if (usbMounted && (recoverStep < INST_RECOVER_SOFT))
    {
        // Soft: configure the CH340 again and restart the protocol
        usbRecSoft = usbRecSoft + 1;
        recoverStep++;
        cdcConfigure();
    }
    else
    {
        // Hard: re-enumerate as if replugged (the stack removes the device first,
        // then resets the port; harmless when nothing is connected)
        if (usbMounted)
        {
            usbRecHard = usbRecHard + 1;
        }
        recoverStep = 0;
        usbReady = false;
        hcd_event_device_attach(1, false);
    }
}

static void sendCmd(uint8_t cmd)
{
    uint8_t buf[5];
    size_t n = ta612cBuildCmd(cmd, buf);
    SerialHost.write(buf, n);
    SerialHost.flush();
}

// Bridge mode, core1 side: instrument -> queue, queue -> instrument
static void bridgeTask1()
{
    while (SerialHost.available() && !queue_is_full(&qToPc))
    {
        uint8_t c = (uint8_t)SerialHost.read();
        queue_try_add(&qToPc, &c);
        ledMark(ledRxMs);
    }

    uint8_t buf[64];
    uint32_t n = 0;
    while ((n < sizeof(buf)) && queue_try_remove(&qToInst, &buf[n]))
    {
        n++;
    }
    if (n > 0)
    {
        SerialHost.write(buf, n);
        SerialHost.flush();
    }
}

static void handleFrame()
{
    ledMark(ledRxMs);
    lastGoodMs = millis();
    recoverStep = 0;

    if (parser.cmd == TA612C_CMD_REALTIME)
    {
        float t[TA612C_CHANNELS];
        bool v[TA612C_CHANNELS];
        if (ta612cDecodeTemps(parser.data, parser.dataLen, t, v))
        {
            mutex_enter_blocking(&dataMtx);
            for (int i = 0; i < TA612C_CHANNELS; i++)
            {
                instData.temp[i] = t[i];
                instData.valid[i] = v[i];
            }
            instData.stampMs = millis();
            if (instData.stampMs == 0)
            {
                instData.stampMs = 1;
            }
            instData.frames++;
            mutex_exit(&dataMtx);
        }
    }
    else if ((parser.cmd == TA612C_CMD_STOP) && (parser.dataLen >= 4))
    {
        mutex_enter_blocking(&dataMtx);
        instData.model = ta612cU16(&parser.data[0]);
        instData.fwVersion = ta612cU16(&parser.data[2]);
        mutex_exit(&dataMtx);
    }
    else if ((parser.cmd == TA612C_CMD_LOGGED) && (logState == LOG_BUSY))
    {
        // Logged frame: N records of 4 x int16 LE (7 records in a full frame, last one shorter)
        uint8_t records = parser.dataLen / (TA612C_CHANNELS * 2);
        for (uint8_t r = 0; r < records; r++)
        {
            if (logCount >= LOG_MAX_RECORDS)
            {
                logOverflow = true;
                break;
            }
            const uint8_t* p = &parser.data[r * TA612C_CHANNELS * 2];
            for (int ch = 0; ch < TA612C_CHANNELS; ch++)
            {
                logData[logCount][ch] = (int16_t)ta612cU16(&p[ch * 2]);
            }
            logCount = logCount + 1;
        }
        logFrames++;
    }
}

static void instrumentTask()
{
    // Protocol phases after the device is mounted and configured
    enum Phase
    {
        P_IDLE,
        P_ASK_VERSION,
        P_WAIT_VERSION,
        P_POLL,
        P_LOG_QUIET,
        P_LOG_RX
    };
    static Phase phase = P_IDLE;
    static uint32_t tPhase = 0;
    static uint32_t tPoll = 0;
    static uint32_t lastBadFrames = 0;
    static bool wasBridge = false;

    // Link watchdog, not while the instrument is legitimately quiet for us
    uint32_t nowW = millis();
    if (usbMounted)
    {
        lastMountedMs = nowW;
        bool busy = bridgeMode || (logState == LOG_BUSY) || logRequest;
        if (busy)
        {
            lastGoodMs = nowW;
        }
        else if ((nowW - lastGoodMs) >= INST_RECOVER_MS)
        {
            recoverLink(nowW);
            phase = P_IDLE;
            return;
        }
    }
    else if ((nowW - lastMountedMs) >= INST_REATTACH_MS)
    {
        lastMountedMs = nowW;
        recoverLink(nowW);
        return;
    }

    if (!usbMounted || !usbReady || !SerialHost.connected())
    {
        if (logState == LOG_BUSY)
        {
            logState = LOG_ERROR;
            ledMark(ledErrMs);
        }
        phase = P_IDLE;
        return;
    }

    // Bridge mode: protocol handling paused, bytes passed through unchanged
    if (bridgeMode)
    {
        bridgeTask1();
        wasBridge = true;
        return;
    }
    if (wasBridge)
    {
        wasBridge = false;
        lastGoodMs = millis();
        parser = Ta612cParser();        // drop any partial frame from the bridge session
        lastBadFrames = 0;
        tPoll = millis() - INST_POLL_MS;
    }

    // Receive
    while (SerialHost.available())
    {
        uint8_t c = (uint8_t)SerialHost.read();
        lastRxMs = millis();
        if (phase == P_LOG_RX)
        {
            if (logRawCount < LOG_RAW_MAX)
            {
                logRaw[logRawCount] = c;
                logRawCount = logRawCount + 1;
            }
            else
            {
                logRawOverflow = true;
            }
        }
        if (parser.feed(c))
        {
            handleFrame();
            if ((phase == P_WAIT_VERSION) && (parser.cmd == TA612C_CMD_STOP))
            {
                phase = P_POLL;
                tPoll = millis() - INST_POLL_MS;
            }
        }
    }

    if (parser.badFrames != lastBadFrames)
    {
        lastBadFrames = parser.badFrames;
        ledMark(ledErrMs);
    }

    mutex_enter_blocking(&dataMtx);
    instData.badFrames = parser.badFrames;
    mutex_exit(&dataMtx);

    uint32_t now = millis();

    switch (phase)
    {
        case P_IDLE:
            phase = P_ASK_VERSION;
            break;

        case P_ASK_VERSION:
            if ((now - usbReadyMs) >= INST_START_DELAY_MS)
            {
                sendCmd(TA612C_CMD_STOP);
                tPhase = now;
                phase = P_WAIT_VERSION;
            }
            break;

        case P_WAIT_VERSION:
            // Version is optional, continue even without reply
            if ((now - tPhase) >= 500)
            {
                phase = P_POLL;
                tPoll = now - INST_POLL_MS;
            }
            break;

        case P_POLL:
            if (logRequest)
            {
                logCount = 0;
                logFrames = 0;
                logOverflow = false;
                logRawCount = 0;
                logRawOverflow = false;
                logState = LOG_BUSY;
                logRequest = false;
                tPhase = now;
                phase = P_LOG_QUIET;
                break;
            }
            if ((now - tPoll) >= INST_POLL_MS)
            {
                tPoll = now;
                sendCmd(TA612C_CMD_REALTIME);
            }
            break;

        case P_LOG_QUIET:
            // Let a pending real-time reply arrive before the download starts
            if ((now - tPhase) >= LOG_QUIET_MS)
            {
                sendCmd(TA612C_CMD_LOGGED);
                tPhase = now;
                phase = P_LOG_RX;
            }
            break;

        case P_LOG_RX:
            // No end marker in the protocol: transfer is finished when the line goes silent
            if (logFrames == 0)
            {
                if ((now - tPhase) >= LOG_START_TIMEOUT)
                {
                    logState = LOG_ERROR;
                    ledMark(ledErrMs);
                    phase = P_POLL;
                    tPoll = now - INST_POLL_MS;
                }
            }
            else if ((now - lastRxMs) >= LOG_IDLE_MS)
            {
                logState = LOG_DONE;
                phase = P_POLL;
                tPoll = now - INST_POLL_MS;
            }
            break;
    }
}

void setup1()
{
    // PIO-USB needs sys clock as a multiple of 12 MHz (120 / 240 MHz)
    uint32_t cpuHz = clock_get_hz(clk_sys);
    if ((cpuHz != 120000000UL) && (cpuHz != 240000000UL))
    {
        while (true)
        {
            Serial.println("Set CPU Speed to 120 or 240 MHz");
            delay(1000);
        }
    }

    pio_usb_configuration_t pioCfg = PIO_USB_DEFAULT_CONFIG;
    pioCfg.pin_dp = PIN_USB_HOST_DP;
    pioCfg.pinout = PIO_USB_PINOUT_DMDP;   // D- = D+ - 1 (needs Pico PIO USB >= 0.6)
    USBHost.configure_pio_usb(1, &pioCfg);

    // Host stack on rhport 1 (PIO-USB), runs on core1
    USBHost.begin(1);
    SerialHost.begin(INST_BAUD);
}

void loop1()
{
    USBHost.task();
    instrumentTask();
}

//--------------------------------------------------------------------
// TinyUSB host callbacks (called from USBHost.task() on core1)
//--------------------------------------------------------------------

static void controlLineDone(tuh_xfer_t* xfer)
{
    (void)xfer;
    usbReadyMs = millis();
    usbReady = true;
}

// After line coding is set, assert DTR and RTS like a PC terminal does
static void lineCodingDone(tuh_xfer_t* xfer)
{
    uint8_t idx = (uint8_t)xfer->user_data;
    uint16_t lineState = CDC_CONTROL_LINE_STATE_DTR | CDC_CONTROL_LINE_STATE_RTS;
    tuh_cdc_set_control_line_state(idx, lineState, controlLineDone, 0);
}

extern "C"
{
    void tuh_cdc_mount_cb(uint8_t idx)
    {
        SerialHost.mount(idx);

        cdcIdx = idx;
        cdcConfigure();

        lastGoodMs = millis();
        usbMounted = true;

        mutex_enter_blocking(&dataMtx);
        instData.mounted = true;
        instData.stampMs = 0;
        mutex_exit(&dataMtx);
    }

    void tuh_cdc_umount_cb(uint8_t idx)
    {
        usbMounted = false;
        usbReady = false;
        SerialHost.umount(idx);

        mutex_enter_blocking(&dataMtx);
        instData.mounted = false;
        instData.stampMs = 0;
        mutex_exit(&dataMtx);
    }
}
