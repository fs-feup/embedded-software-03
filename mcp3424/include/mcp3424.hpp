// ------------------------------------------------------------------------------------
//
//    Vicente Rendo @ FSFEUP
//    v0.0.0
//
//    ▄▄▄      ▄▄▄  ▄▄▄▄▄▄▄ ▄▄▄▄▄▄▄   ▄▄▄▄▄▄▄  ▄▄▄  ▄▄▄ ▄▄▄▄▄▄▄  ▄▄▄  ▄▄▄
//    ████▄  ▄████ ███▀▀▀▀▀ ███▀▀███▄ ▀▀▀▀████ ███  ███ ▀▀▀▀████ ███  ███
//    ███▀████▀███ ███      ███▄▄███▀   ▄▄██▀  ███▄▄███    ▄██▀  ███▄▄███
//    ███  ▀▀  ███ ███      ███▀▀▀▀       ███▄  ▀▀▀████  ▄███▄▄▄  ▀▀▀████
//    ███      ███ ▀███████ ███       ███████▀     ████ ████████     ████
//
//    ▄▀▀▄ █▀▀▄ ▀█▀     █    ▀ █▄▄  ▄ ▄▄  ▄▄▄  ▄ ▄▄ ▄  ▄
//    █▀▀█ █▀▀   █      █    █ █  █ █▀   █  █  █▀   █  █
//    ▀  ▀ ▀    ▀▀▀     ▀▀▀▀ ▀ ▀▀▀  ▀     ▀▀▀▀ ▀     ▀▀█
//                                                   ▀▀
//
// ------------------------------------------------------------------------------------
// “X.X.X” references point to the MCP342x Reference Manual:
// https://ww1.microchip.com/downloads/aemDocuments/documents/OTH/ProductDocuments/DataSheets/22088c.pdf
// ------------------------------------------------------------------------------------

#include <Wire.h>
#include <sys/types.h>

#include <cstdint>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <variant>
#include <vector>

namespace mcp3424 {

enum class Error : uint8_t {
  I2cTransmitError,  // Failed to transmit on I2C
  NoResultAvailable  // No result available from the device
};

// 5.3.2, Table 5-3 --- "Address Bits vs. Address Selection Pins"
enum class AdrPinState : uint8_t { Low = 0, Float = 1, High = 2 };
struct AdrPinStateCombination {
  AdrPinState adr0;
  AdrPinState adr1;

  // Convert Adr0/Adr1 combination into 3-bit user-defined part of I2C address
  // byte (5.3.1)
  uint8_t user_address() {
    constexpr uint8_t conversion_table[3][3] = {
        {0b000, 0b001, 0b010},  // Adr0 Low
        {0b011, 0b000, 0b111},  // Adr0 Float
        {0b100, 0b101, 0b110}   // Adr0 High
    };

    return conversion_table[(uint8_t)adr0][(uint8_t)adr1];
  }
};

// 5.2 --- Configuration Register
struct Configuration {
  enum class ConversionMode : bool {
    Continuous = 1,
    OneShot = 0,
  };

  enum class ChannelSelection : uint8_t {
    Ch1 = 0b00,
    Ch2 = 0b01,
    Ch3 = 0b10,
    Ch4 = 0b11,
  };

  enum class SamplingRate : uint8_t {
    Sps240 = 0b00,   // 12-bit resolution (240 SPS)
    Sps60 = 0b01,    // 14-bit resolution (60 SPS)
    Sps15 = 0b10,    // 16-bit resolution (15 SPS)
    Sps3_75 = 0b11,  // 18-bit resolution (3.75 SPS)
  };

  static uint8_t resolution(SamplingRate sampling_rate) {
    switch (sampling_rate) {
      case SamplingRate::Sps240:
        return 12;
      case SamplingRate::Sps60:
        return 14;
      case SamplingRate::Sps15:
        return 16;
      case SamplingRate::Sps3_75:
        return 18;
      default:
        return 0;
    }
  }

  enum class Gain : uint8_t {
    x1 = 0b00,
    x2 = 0b01,
    x4 = 0b10,
    x8 = 0b11,
  };

  bool RDY = false;                                // Ready
  ChannelSelection C = ChannelSelection::Ch1;      // Channel Selection
  ConversionMode OC = ConversionMode::Continuous;  // Conversion Mode
  SamplingRate S = SamplingRate::Sps240;           // Sample Rate
  Gain G = Gain::x1;                               // Gain

  uint8_t byte() {
    uint8_t b = 0;

    b |= RDY;
    b <<= 1;

    b |= (uint8_t)C;
    b <<= 2;

    b |= (bool)OC;
    b <<= 1;

    b |= (uint8_t)S;
    b <<= 2;

    b |= (uint8_t)G;
    b <<= 2;

    return b;
  }
};

// 5.3.4 --- Reading Output Codes and Configuration Byte from the Device
typedef int32_t OutputData;
struct Output {
  OutputData data;
  Configuration config;
};

// 5.3 --- "I2C Serial Communications"
class I2cWrapper {
  static constexpr uint8_t DEVICE_CODE =
      0b1101;  // 1101 (same for all MCP342X devices, programmed at factory)

  TwoWire &wire;

  uint8_t address_7bit;  // address byte with LSB (R/W) set to 0.

  I2cWrapper(uint8_t address_7bit, TwoWire &wire) : wire(wire) {}

  enum class MessageMode : bool { Write = 0, Read = 1 };

  std::optional<Error> transmit(MessageMode mode, std::vector<uint8_t> bytes) {
    wire.beginTransmission(address_7bit);
    for (uint8_t byte : bytes) {
      wire.write(byte);
    }
    if (wire.endTransmission() > 0) {
      return Error::I2cTransmitError;
    }
    return std::nullopt;
  }

public:
  static I2cWrapper create(AdrPinStateCombination adr, TwoWire &wire) {
    auto address_7bit = ((DEVICE_CODE << 3) | adr.user_address());
    return I2cWrapper(address_7bit, wire);
  }

  // 5.3.3 --- WRITING A CONFIGURATION BYTE TO THE DEVICE
  auto set_config(Configuration config) { return transmit(MessageMode::Write, {config.byte()}); }

  // 5.3.4 --- READING OUTPUT CODES AND CONFIGURATION BYTE FROM THE DEVICE
  std::optional<Output> read_output(Configuration::SamplingRate current_sampling_rate) {
    OutputData data;
    uint8_t config_byte;

    size_t raw_data_size = Configuration::resolution(current_sampling_rate) >= 18 ? 3 : 2;

    const size_t output_raw_size = raw_data_size + 1;  // +1 -> configuration

    const size_t bytes_available = wire.requestFrom(address_7bit, output_raw_size);

    if (bytes_available < output_raw_size) {
      return std::nullopt;
    }

    size_t offset = sizeof(data) - raw_data_size;

    uint i = 0;
    while (i < output_raw_size && wire.available()) {
      size_t writing_at_i = offset + i;

      int byte = wire.read();
      if (byte < 0) {
        break;
      }

      if (writing_at_i < sizeof(data)) {
        std::memcpy(reinterpret_cast<uint8_t *>(&data) + writing_at_i, &byte, 1);
      } else {
        config_byte = byte;
      }
    }

    if (i != output_raw_size) {
      return std::nullopt;
    }

    Configuration config{};

    config.RDY = (config_byte >> 7) & 0b1;
    config.C = (Configuration::ChannelSelection)((config_byte >> 5) & 0b11);
    config.OC = (Configuration::ConversionMode)((config_byte >> 4) & 0b1);
    config.S = (Configuration::SamplingRate)((config_byte >> 2) & 0b11);
    config.G = (Configuration::Gain)((config_byte >> 0) & 0b11);

    Output output{.data = data, .config = config};

    return output;
  }
};

class Mcp3424 {
  I2cWrapper i2c;
  Configuration _current_configuration;

  auto apply_current_config() { return i2c.set_config(_current_configuration); }

  Mcp3424(I2cWrapper i2c, Configuration current_config)
      : i2c(i2c), _current_configuration(current_config) {}

public:
  static std::variant<Mcp3424, Error> create(AdrPinStateCombination adr, TwoWire &wire = Wire) {
    auto config = Configuration{.RDY = false,
                                .C = Configuration::ChannelSelection::Ch1,
                                .OC = Configuration::ConversionMode::OneShot,
                                .S = Configuration::SamplingRate::Sps240,
                                .G = Configuration::Gain::x1};

    auto i2c = I2cWrapper::create(adr, wire);
    if (auto error = i2c.set_config(config)) {
      return error.value();
    }

    return Mcp3424(i2c, config);
  }

  // ----------------- Configuration -----------------

  auto set_channel(Configuration::ChannelSelection channel) {
    _current_configuration.C = channel;
    return apply_current_config();
  }

  auto set_conversion_mode(Configuration::ConversionMode conversion_mode) {
    _current_configuration.OC = conversion_mode;
    return apply_current_config();
  }

  auto set_sampling_rate(Configuration::SamplingRate sampling_rate) {
    _current_configuration.S = sampling_rate;
    return apply_current_config();
  }

  auto set_gain(Configuration::Gain gain) {
    _current_configuration.G = gain;
    return apply_current_config();
  }

  auto current_configuration() { return _current_configuration; }

  void load_configuration(Configuration new_config) {
    auto current_config = current_configuration();
    if (new_config.C != current_config.C) set_channel(new_config.C);
    if (new_config.OC != current_config.OC) set_conversion_mode(new_config.OC);
    if (new_config.S != current_config.S) set_sampling_rate(new_config.S);
    if (new_config.G != current_config.G) set_gain(new_config.G);
  }

  // -------------------- Actions --------------------

  // Initiate conversion as configured
  std::optional<Error> initiate_conversion() {
    auto trigger_config = _current_configuration;
    trigger_config.RDY = true;

    return i2c.set_config(trigger_config);
  }

  // Read latest conversion result
  std::optional<OutputData> get_latest() {
    auto output_opt = i2c.read_output(_current_configuration.S);
    if (!output_opt) {
      return std::nullopt;
    }
    Output output = output_opt.value();

    auto updated_config = output.config;
    updated_config.RDY = false;
    _current_configuration = updated_config;

    return output.data;
  }

private:
  std::variant<OutputData, Error> initiate_and_fetch() {
    if (auto error = initiate_conversion()) {
      return error.value();
    }

    if (auto data = get_latest()) {
      return data.value();
    } else {
      return Error::NoResultAvailable;
    }
  };

public:
  // Trigger one-shot conversion on currently-configured channel and return the result.
  auto get_oneshot() {
    auto original_config = current_configuration();

    set_conversion_mode(Configuration::ConversionMode::OneShot);

    auto result = initiate_and_fetch();

    load_configuration(original_config);

    return result;
  }
};
}  // namespace mcp3424
