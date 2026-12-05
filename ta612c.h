// ta612c.h
// TASI TA612C (4-channel thermocouple thermometer) binary protocol.
// Plain C++, no Arduino dependency (unit-testable on PC).
//
// UART: 9600 8N1 (CH340 inside the instrument)
// Frame: [HDR0] [HDR1] [CMD] [LEN] [DATA x (LEN-3)] [SUM]
//   Header differs by direction (verified on real device):
//   PC -> device: AA 55, device -> PC: 55 AA
//   LEN counts CMD + LEN + DATA + SUM, so total frame size = LEN + 2
//   SUM = low 8 bits of the sum of all preceding bytes (header included)
// Multi-byte values are little-endian.
//
// Commands (PC -> device):
//   0x00 stop sending, device replies with model (0x0264 = 612) and FW version (x100)
//   0x01 start real-time sending, device replies with 4 x int16 temperatures (x10, degC)
//   0x02 start sending logged data
// Open (disconnected) probe reads as 28000 (2800.0 degC).

#ifndef TA612C_H
#define TA612C_H

#include <stdint.h>
#include <stddef.h>

#define TA612C_REQ_HDR0     0xAA        // request header (PC -> device)
#define TA612C_REQ_HDR1     0x55
#define TA612C_HDR0         0x55        // response header (device -> PC)
#define TA612C_HDR1         0xAA
#define TA612C_CMD_STOP     0x00
#define TA612C_CMD_REALTIME 0x01
#define TA612C_CMD_LOGGED   0x02
#define TA612C_CHANNELS     4
#define TA612C_RAW_OPEN     28000
#define TA612C_DATA_MAX     62
#define TA612C_MODEL        0x0264

// Build a data-less command frame, returns frame length (always 5)
static inline size_t ta612cBuildCmd(uint8_t cmd, uint8_t* buf)
{
    buf[0] = TA612C_REQ_HDR0;
    buf[1] = TA612C_REQ_HDR1;
    buf[2] = cmd;
    buf[3] = 3;
    buf[4] = (uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]);
    return 5;
}

class Ta612cParser
{
public:
    uint8_t cmd = 0;
    uint8_t dataLen = 0;
    uint8_t data[TA612C_DATA_MAX];
    uint32_t badFrames = 0;

    // Feed one received byte, returns true when a complete valid frame is available
    bool feed(uint8_t b)
    {
        switch (state)
        {
            case S_HDR0:
                if (b == TA612C_HDR0)
                {
                    sum = b;
                    state = S_HDR1;
                }
                break;

            case S_HDR1:
                if (b == TA612C_HDR1)
                {
                    sum += b;
                    state = S_CMD;
                }
                else
                {
                    state = (b == TA612C_HDR0) ? S_HDR1 : S_HDR0;
                    sum = b;
                }
                break;

            case S_CMD:
                cmd = b;
                sum += b;
                state = S_LEN;
                break;

            case S_LEN:
                if ((b < 3) || ((b - 3) > TA612C_DATA_MAX))
                {
                    badFrames++;
                    state = S_HDR0;
                    break;
                }
                sum += b;
                dataLen = (uint8_t)(b - 3);
                pos = 0;
                state = (dataLen > 0) ? S_DATA : S_SUM;
                break;

            case S_DATA:
                data[pos++] = b;
                sum += b;
                if (pos >= dataLen)
                {
                    state = S_SUM;
                }
                break;

            case S_SUM:
                state = S_HDR0;
                if (b == sum)
                {
                    return true;
                }
                badFrames++;
                break;
        }
        return false;
    }

private:
    enum State
    {
        S_HDR0,
        S_HDR1,
        S_CMD,
        S_LEN,
        S_DATA,
        S_SUM
    };

    State state = S_HDR0;
    uint8_t pos = 0;
    uint8_t sum = 0;
};

static inline uint16_t ta612cU16(const uint8_t* p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

// Decode real-time frame data into temperatures in degC.
// valid[i] is false for an open probe. Returns false if data is too short.
static inline bool ta612cDecodeTemps(const uint8_t* data, uint8_t len, float* temp, bool* valid)
{
    if (len < (TA612C_CHANNELS * 2))
    {
        return false;
    }
    for (int i = 0; i < TA612C_CHANNELS; i++)
    {
        int16_t raw = (int16_t)ta612cU16(&data[i * 2]);
        valid[i] = (raw != TA612C_RAW_OPEN);
        temp[i] = raw / 10.0f;
    }
    return true;
}

#endif
