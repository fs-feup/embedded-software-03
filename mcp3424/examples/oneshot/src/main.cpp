#include <Arduino.h>
#include <Wire.h>

#include <mcp3424.hpp>
#include <memory>

#include "core_pins.h"

using mcp3424::AdrPinState;
using mcp3424::Mcp3424;

std::unique_ptr<Mcp3424> mcp;

void setup() {
  Serial.begin(115200);

  auto mcp_r = Mcp3424::create({AdrPinState::Float, AdrPinState::Float}, Wire);

  if (auto* err = std::get_if<mcp3424::Error>(&mcp_r)) {
    Serial.printf("Failed to initialize MCP3424. (%u)\n", err);
    while (1) delay(999);
  }

  mcp = std::make_unique<Mcp3424>(std::move(std::get<Mcp3424>(mcp_r)));

  mcp->set_channel(mcp3424::Configuration::ChannelSelection::Ch2);
  mcp->set_conversion_mode(mcp3424::Configuration::ConversionMode::Continuous);
  mcp->set_sampling_rate(mcp3424::Configuration::SamplingRate::Sps240);
  mcp->set_gain(mcp3424::Configuration::Gain::x4);
}
void loop() {
  auto latest_opt = mcp->get_latest();

  if (!latest_opt) return;
  auto latest = latest_opt.value();

  Serial.printf("MCP3424 reading: %d\n", latest);
}
