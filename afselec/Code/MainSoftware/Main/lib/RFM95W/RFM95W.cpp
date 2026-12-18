#include "RFM95W.h"

#include <math.h>
#include <initializer_list>
#include "hardware/clocks.h"
#include "hardware/gpio.h"

// ============================================================================
// PIO SPI, mode 0 (CPOL 0, CPHA 0), 8-bit frames, MSB first. 4 PIO cycles per bit.
//
//   .program spi_cpha0
//   .side_set 1
//       out pins, 1  side 0 [1]   ; MOSI changes while SCK is low (stalls here when idle)
//       in  pins, 1  side 1 [1]   ; MISO sampled on the SCK rising edge
//
// Hand-assembled (same encoding pioasm produces), so the library needs no pioasm step.
// ============================================================================
namespace {
const uint16_t SPI_CPHA0_INSTR[] = {
    0x6101,   // out pins, 1  side 0 [1]
    0x5101,   // in  pins, 1  side 1 [1]
};
const pio_program_t SPI_CPHA0_PROGRAM = {SPI_CPHA0_INSTR, 2, -1};

constexpr uint8_t LONG_RANGE_MODE  = 0x80;   // RegOpMode: LoRa
constexpr uint8_t LOW_FREQ_MODE_ON = 0x08;   // RegOpMode: registers for the < 525 MHz port
constexpr uint8_t PA_BOOST         = 0x80;   // RegPaConfig: RFM95W only has PA_BOOST wired out
constexpr uint8_t WRITE_BIT        = 0x80;
constexpr uint8_t DIO0_RX_DONE     = 0x00;   // RegDioMapping1 bits 7:6
constexpr uint8_t DIO0_TX_DONE     = 0x40;
constexpr double  FXOSC            = 32e6;

uint minPin(uint a, uint b) { return a < b ? a : b; }
uint maxPin(uint a, uint b) { return a > b ? a : b; }
} // namespace

RFM95W::RFM95W(uint csPin, uint sckPin, uint mosiPin, uint misoPin, uint rstPin, uint dio0Pin,
               uint32_t spiHz, PIO pio)
    : cs_(csPin), sck_(sckPin), mosi_(mosiPin), miso_(misoPin), rst_(rstPin), dio0_(dio0Pin),
      spiHz_(spiHz), pio_(pio), autoPio_(pio == nullptr) {}

// ============================================================================
// Bus
// ============================================================================
bool RFM95W::initPins()
{
    if (pinsReady_) return true;

    gpio_init(cs_);
    gpio_disable_pulls(cs_);
    gpio_put(cs_, 1);
    gpio_set_dir(cs_, GPIO_OUT);
    if (rst_ != NO_PIN) {
        // Driven high, not left floating: RP2350 pads power up with a pull-down, which can be
        // strong enough to hold the radio in reset
        gpio_init(rst_);
        gpio_disable_pulls(rst_);
        gpio_put(rst_, 1);
        gpio_set_dir(rst_, GPIO_OUT);
    }
    if (dio0_ != NO_PIN) {
        gpio_init(dio0_);
        gpio_set_dir(dio0_, GPIO_IN);
        gpio_pull_down(dio0_);
    }

    // Take a state machine whose GPIO window covers all three SPI pins
    const uint lo = minPin(minPin(sck_, mosi_), miso_);
    const uint hi = maxPin(maxPin(sck_, mosi_), miso_);
    if (pio_) {
        int sm = pio_claim_unused_sm(pio_, false);
        if (sm < 0 || !pio_can_add_program(pio_, &SPI_CPHA0_PROGRAM)) {
            if (sm >= 0) pio_sm_unclaim(pio_, sm);
            return false;
        }
        sm_ = (uint)sm;
        offset_ = pio_add_program(pio_, &SPI_CPHA0_PROGRAM);
    } else if (!pio_claim_free_sm_and_add_program_for_gpio_range(&SPI_CPHA0_PROGRAM, &pio_, &sm_,
                                                                 &offset_, lo, hi - lo + 1, true)) {
        pio_ = nullptr;
        return false;
    }

    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, offset_, offset_ + 1);
    sm_config_set_sideset(&c, 1, false, false);
    sm_config_set_out_pins(&c, mosi_, 1);
    sm_config_set_in_pins(&c, miso_);
    sm_config_set_sideset_pins(&c, sck_);
    sm_config_set_out_shift(&c, false, true, 8);   // MSB first, autopull every 8 bits
    sm_config_set_in_shift(&c, false, true, 8);    // MSB first, autopush every 8 bits

    pio_gpio_init(pio_, mosi_);
    pio_gpio_init(pio_, miso_);
    pio_gpio_init(pio_, sck_);
    gpio_disable_pulls(mosi_);
    gpio_disable_pulls(sck_);
    gpio_pull_up(miso_);   // reads 0xFF (not random) if nothing drives MISO; avoids RP2350 erratum E9
    pio_sm_set_consecutive_pindirs(pio_, sm_, mosi_, 1, true);
    pio_sm_set_consecutive_pindirs(pio_, sm_, sck_, 1, true);
    pio_sm_set_consecutive_pindirs(pio_, sm_, miso_, 1, false);

    pio_sm_init(pio_, sm_, offset_, &c);
    pinsReady_ = true;
    setSpiFrequency(spiHz_);
    pio_sm_set_enabled(pio_, sm_, true);
    return true;
}

void RFM95W::end()
{
    if (!pinsReady_) return;
    pio_sm_set_enabled(pio_, sm_, false);
    pio_remove_program(pio_, &SPI_CPHA0_PROGRAM, offset_);
    pio_sm_unclaim(pio_, sm_);
    for (uint p : {cs_, sck_, mosi_, miso_, rst_, dio0_}) {
        if (p == NO_PIN) continue;
        gpio_init(p);   // SIO input
        gpio_disable_pulls(p);
    }
    if (autoPio_) pio_ = nullptr;   // pick a free one again next time
    pinsReady_ = false;
}

void RFM95W::setSpiFrequency(uint32_t hz)
{
    spiHz_ = hz < 10'000'000u ? hz : 10'000'000u;   // SX1276 max 10 MHz
    if (!pinsReady_ || spiHz_ == 0) return;
    float div = (float)clock_get_hz(clk_sys) / (4.0f * (float)spiHz_);
    if (div < 1.0f) div = 1.0f;
    pio_sm_set_clkdiv(pio_, sm_, div);
}

void RFM95W::transfer(uint8_t first, const uint8_t* tx, uint8_t* rx, size_t len)
{
    io_rw_8* txf = (io_rw_8*)&pio_->txf[sm_];   // byte write: replicated, so the MSBs hold it
    io_rw_8* rxf = (io_rw_8*)&pio_->rxf[sm_];   // byte read: the 8 bits shifted in

    gpio_put(cs_, 0);
    size_t txLeft = len + 1, rxLeft = len + 1;
    bool firstOut = true, firstIn = true;
    while (txLeft || rxLeft) {
        if (txLeft && !pio_sm_is_tx_fifo_full(pio_, sm_)) {
            *txf = firstOut ? first : (tx ? *tx++ : 0);
            firstOut = false;
            --txLeft;
        }
        if (rxLeft && !pio_sm_is_rx_fifo_empty(pio_, sm_)) {
            uint8_t b = *rxf;
            if (!firstIn && rx) *rx++ = b;
            firstIn = false;
            --rxLeft;
        }
    }
    // The last byte is pushed while SCK is still high; let the clock finish before releasing CS
    busy_wait_us_32(1);
    gpio_put(cs_, 1);
}

uint8_t RFM95W::readRegister(uint8_t reg)
{
    uint8_t v = 0;
    transfer(reg & 0x7F, nullptr, &v, 1);
    return v;
}

void RFM95W::writeRegister(uint8_t reg, uint8_t value)
{
    transfer(reg | WRITE_BIT, &value, nullptr, 1);
}

void RFM95W::readBurst(uint8_t reg, uint8_t* buf, size_t len)
{
    transfer(reg & 0x7F, nullptr, buf, len);
}

void RFM95W::writeBurst(uint8_t reg, const uint8_t* buf, size_t len)
{
    transfer(reg | WRITE_BIT, buf, nullptr, len);
}

bool RFM95W::dio0()
{
    return dio0_ != NO_PIN && gpio_get(dio0_);
}

// ============================================================================
// Setup
// ============================================================================
void RFM95W::reset()
{
    if (rst_ == NO_PIN) { sleep_ms(10); return; }
    gpio_set_dir(rst_, GPIO_OUT);
    gpio_put(rst_, 0);              // hold low >= 100 us
    sleep_us(200);
    gpio_put(rst_, 1);              // release (driven high)
    sleep_ms(10);                   // datasheet: 5 ms before the chip is ready
}

uint8_t RFM95W::version()
{
    return readRegister(REG_VERSION);
}

bool RFM95W::isConnected()
{
    return pinsReady_ && version() == VERSION_VALUE;
}

bool RFM95W::begin()
{
    if (!initPins()) return false;
    reset();
    if (version() != VERSION_VALUE) return false;

    // The LoRa bit can only be changed in sleep mode
    writeRegister(REG_OP_MODE, 0x00);
    sleep_ms(1);
    writeRegister(REG_OP_MODE, LONG_RANGE_MODE | (lowFrequency() ? LOW_FREQ_MODE_ON : 0));
    sleep_ms(1);
    if (!(readRegister(REG_OP_MODE) & LONG_RANGE_MODE)) return false;

    // The whole 256-byte FIFO is used for both directions (never both at once)
    writeRegister(REG_FIFO_TX_BASE_ADDR, 0x00);
    writeRegister(REG_FIFO_RX_BASE_ADDR, 0x00);
    writeRegister(REG_LNA, readRegister(REG_LNA) | 0x03);   // LNA boost (HF port)
    writeRegister(REG_MODEM_CONFIG_3, 0x04);                // AGC on
    writeRegister(REG_IRQ_FLAGS_MASK, 0x00);

    applySettings();
    standby();
    clearIrqFlags();
    return true;
}

void RFM95W::applySettings()
{
    setFrequency(freqHz_);
    setTxPower(txPower_);
    setBandwidth(bw_);
    setCodingRate(cr_);
    setSpreadingFactor(sf_);
    setPreambleLength(preamble_);
    setSyncWord(syncWord_);
    setCrc(crc_);
}

// ============================================================================
// Configuration
// ============================================================================
bool RFM95W::setFrequency(uint32_t hz)
{
    if (hz < 137'000'000u || hz > 1'020'000'000u) return false;
    const bool wasLow = lowFrequency();
    freqHz_ = hz;
    if (!pinsReady_) return true;

    if (wasLow != lowFrequency()) {   // LowFrequencyModeOn also needs sleep mode
        const Mode m = getMode();
        setMode(Mode::Sleep);
        setMode(m == Mode::Sleep ? Mode::Sleep : Mode::Standby);
    }
    const uint32_t frf = (uint32_t)llround((double)hz * (1 << 19) / FXOSC);
    writeRegister(REG_FRF_MSB, (uint8_t)(frf >> 16));
    writeRegister(REG_FRF_MID, (uint8_t)(frf >> 8));
    writeRegister(REG_FRF_LSB, (uint8_t)frf);
    setBandwidth(bw_);   // the 500 kHz errata settings depend on the band
    return true;
}

uint32_t RFM95W::getFrequency()
{
    uint8_t b[3];
    readBurst(REG_FRF_MSB, b, 3);
    const uint32_t frf = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
    return (uint32_t)llround((double)frf * FXOSC / (1 << 19));
}

void RFM95W::setTxPower(int dbm)
{
    if (dbm < 2) dbm = 2;
    if (dbm > 20) dbm = 20;
    if (dbm > 17 && dbm < 20) dbm = 17;
    txPower_ = dbm;
    if (!pinsReady_) return;

    if (dbm == 20) {
        writeRegister(REG_PA_DAC, 0x87);       // +20 dBm high-power mode (max 1% duty cycle)
        setOcp(140);
        writeRegister(REG_PA_CONFIG, PA_BOOST | 0x70 | 15);
    } else {
        writeRegister(REG_PA_DAC, 0x84);       // default
        setOcp(100);
        writeRegister(REG_PA_CONFIG, PA_BOOST | 0x70 | (uint8_t)(dbm - 2));   // Pout = 2 + OutputPower
    }
}

void RFM95W::setOcp(uint8_t mA)
{
    uint8_t trim;
    if (mA <= 120)      trim = (uint8_t)((mA < 45 ? 45 : mA) - 45) / 5;
    else if (mA <= 240) trim = (uint8_t)((mA + 30) / 10);
    else                trim = 27;
    writeRegister(REG_OCP, 0x20 | (trim & 0x1F));
}

void RFM95W::setSpreadingFactor(uint8_t sf)
{
    if (sf < 6) sf = 6;
    if (sf > 12) sf = 12;
    sf_ = sf;
    if (!pinsReady_) return;
    writeRegister(REG_DETECT_OPTIMIZE, (readRegister(REG_DETECT_OPTIMIZE) & 0xF8) | (sf == 6 ? 0x05 : 0x03));
    writeRegister(REG_DETECTION_THRESH, sf == 6 ? 0x0C : 0x0A);
    writeRegister(REG_MODEM_CONFIG_2, (readRegister(REG_MODEM_CONFIG_2) & 0x0F) | (uint8_t)(sf << 4));
    updateLowDataRateOptimize();
}

uint8_t RFM95W::getSpreadingFactor()
{
    return readRegister(REG_MODEM_CONFIG_2) >> 4;
}

uint32_t RFM95W::bandwidthHz(Bandwidth bw)
{
    static const uint32_t HZ[] = {7800, 10400, 15600, 20800, 31250, 41700, 62500, 125000, 250000, 500000};
    const uint8_t i = (uint8_t)bw;
    return i < 10 ? HZ[i] : 125000;
}

RFM95W::Bandwidth RFM95W::bandwidthFromHz(uint32_t hz)
{
    for (uint8_t i = 0; i < 9; i++)
        if (hz <= bandwidthHz((Bandwidth)i)) return (Bandwidth)i;
    return Bandwidth::BW500k;
}

void RFM95W::setBandwidth(Bandwidth bw)
{
    bw_ = bw;
    if (!pinsReady_) return;
    writeRegister(REG_MODEM_CONFIG_1, (readRegister(REG_MODEM_CONFIG_1) & 0x0F) | (uint8_t)((uint8_t)bw << 4));

    // Errata 2.1: receiver sensitivity at 500 kHz bandwidth
    if (bw == Bandwidth::BW500k) {
        writeRegister(REG_HIGH_BW_OPTIMIZE1, 0x02);
        writeRegister(REG_HIGH_BW_OPTIMIZE2, lowFrequency() ? 0x7F : 0x64);
    } else {
        writeRegister(REG_HIGH_BW_OPTIMIZE1, 0x03);
    }
    updateLowDataRateOptimize();
}

RFM95W::Bandwidth RFM95W::getBandwidth()
{
    return (Bandwidth)(readRegister(REG_MODEM_CONFIG_1) >> 4);
}

void RFM95W::setCodingRate(uint8_t denominator)
{
    if (denominator < 5) denominator = 5;
    if (denominator > 8) denominator = 8;
    cr_ = denominator;
    if (!pinsReady_) return;
    writeRegister(REG_MODEM_CONFIG_1, (readRegister(REG_MODEM_CONFIG_1) & 0xF1) | (uint8_t)((denominator - 4) << 1));
}

uint8_t RFM95W::getCodingRate()
{
    return (uint8_t)(((readRegister(REG_MODEM_CONFIG_1) >> 1) & 0x07) + 4);
}

void RFM95W::setPreambleLength(uint16_t symbols)
{
    preamble_ = symbols;
    if (!pinsReady_) return;
    writeRegister(REG_PREAMBLE_MSB, (uint8_t)(symbols >> 8));
    writeRegister(REG_PREAMBLE_LSB, (uint8_t)symbols);
}

uint16_t RFM95W::getPreambleLength()
{
    return (uint16_t)((readRegister(REG_PREAMBLE_MSB) << 8) | readRegister(REG_PREAMBLE_LSB));
}

void RFM95W::setSyncWord(uint8_t sw)
{
    syncWord_ = sw;
    if (pinsReady_) writeRegister(REG_SYNC_WORD, sw);
}

uint8_t RFM95W::getSyncWord()
{
    return readRegister(REG_SYNC_WORD);
}

void RFM95W::setCrc(bool on)
{
    crc_ = on;
    if (!pinsReady_) return;
    const uint8_t v = readRegister(REG_MODEM_CONFIG_2);
    writeRegister(REG_MODEM_CONFIG_2, on ? (v | 0x04) : (v & ~0x04));
}

bool RFM95W::getCrc()
{
    return readRegister(REG_MODEM_CONFIG_2) & 0x04;
}

void RFM95W::updateLowDataRateOptimize()
{
    // Required when one symbol lasts longer than 16 ms (e.g. SF11/SF12 at 125 kHz)
    const float symbolMs = (float)(1u << sf_) * 1000.0f / (float)bandwidthHz(bw_);
    const uint8_t v = readRegister(REG_MODEM_CONFIG_3);
    writeRegister(REG_MODEM_CONFIG_3, symbolMs > 16.0f ? (v | 0x08) : (v & ~0x08));
}

// ============================================================================
// Modes
// ============================================================================
void RFM95W::setMode(Mode m)
{
    const bool fromSleep = (readRegister(REG_OP_MODE) & 0x07) == (uint8_t)Mode::Sleep;
    writeRegister(REG_OP_MODE, LONG_RANGE_MODE | (lowFrequency() ? LOW_FREQ_MODE_ON : 0) | (uint8_t)m);
    // Leaving sleep starts the crystal oscillator (TS_OSC, 250 us typ.); the new mode only
    // takes effect (and reads back) after that
    if (fromSleep && m != Mode::Sleep) sleep_us(500);
}

RFM95W::Mode RFM95W::getMode()
{
    return (Mode)(readRegister(REG_OP_MODE) & 0x07);
}

// ============================================================================
// Transmit
// ============================================================================
bool RFM95W::isTransmitting()
{
    return getMode() == Mode::Tx;
}

bool RFM95W::startSend(const uint8_t* data, size_t len)
{
    if (!pinsReady_ || len == 0 || len > MAX_PAYLOAD || getMode() == Mode::Tx) return false;
    standby();
    writeRegister(REG_DIO_MAPPING_1, DIO0_TX_DONE);
    writeRegister(REG_FIFO_ADDR_PTR, 0x00);
    writeBurst(REG_FIFO, data, len);
    writeRegister(REG_PAYLOAD_LENGTH, (uint8_t)len);
    clearIrqFlags();
    setMode(Mode::Tx);   // the chip returns to standby by itself when done
    return true;
}

bool RFM95W::txDone()
{
    if (dio0_ != NO_PIN && !gpio_get(dio0_)) return false;
    if (!(irqFlags() & IRQ_TX_DONE)) return false;
    clearIrqFlags(IRQ_TX_DONE);
    return true;
}

bool RFM95W::send(const uint8_t* data, size_t len, uint32_t timeoutMs)
{
    if (timeoutMs == 0) timeoutMs = timeOnAirUs(len) / 1000 + 50;
    if (!startSend(data, len)) return false;
    const absolute_time_t deadline = make_timeout_time_ms(timeoutMs);
    while (!time_reached(deadline)) {
        if (txDone()) return true;
        sleep_us(200);
    }
    standby();   // give up on this packet
    return false;
}

// ============================================================================
// Receive
// ============================================================================
void RFM95W::startReceive()
{
    standby();
    writeRegister(REG_DIO_MAPPING_1, DIO0_RX_DONE);
    writeRegister(REG_FIFO_ADDR_PTR, 0x00);
    clearIrqFlags();
    setMode(Mode::RxContinuous);
}

bool RFM95W::available()
{
    if (dio0_ != NO_PIN && !gpio_get(dio0_)) return false;
    return irqFlags() & IRQ_RX_DONE;
}

int RFM95W::readPacket(uint8_t* buf, size_t maxLen)
{
    const uint8_t flags = irqFlags();
    if (!(flags & IRQ_RX_DONE)) return 0;
    clearIrqFlags();
    if (flags & IRQ_CRC_ERROR) return -1;

    size_t n = readRegister(REG_RX_NB_BYTES);
    writeRegister(REG_FIFO_ADDR_PTR, readRegister(REG_FIFO_RX_CURRENT));
    if (n > maxLen) n = maxLen;
    if (n) readBurst(REG_FIFO, buf, n);
    return (int)n;
}

float RFM95W::packetSnr()
{
    return (float)(int8_t)readRegister(REG_PKT_SNR_VALUE) * 0.25f;
}

float RFM95W::packetRssi()
{
    const float offset = lowFrequency() ? -164.0f : -157.0f;
    const float snr = packetSnr();
    float r = offset + (float)readRegister(REG_PKT_RSSI_VALUE);
    if (snr < 0) r += snr;   // below the noise floor the packet is weaker than RegPktRssi says
    return r;
}

float RFM95W::rssi()
{
    return (lowFrequency() ? -164.0f : -157.0f) + (float)readRegister(REG_RSSI_VALUE);
}

// ============================================================================
// Time on air (SX1276 datasheet 4.1.1.7)
// ============================================================================
uint32_t RFM95W::timeOnAirUs(size_t len)
{
    const double bw = (double)bandwidthHz(bw_);
    const double tSym = (double)(1u << sf_) / bw;                   // s
    const bool ldro = tSym > 0.016;
    const double tPreamble = ((double)preamble_ + 4.25) * tSym;
    const double num = 8.0 * (double)len - 4.0 * sf_ + 28 + (crc_ ? 16 : 0);   // explicit header
    const double den = 4.0 * (sf_ - (ldro ? 2 : 0));
    double extra = ceil(num / den) * (double)cr_;
    if (extra < 0) extra = 0;
    const double nPayload = 8.0 + extra;
    return (uint32_t)((tPreamble + nPayload * tSym) * 1e6);
}
