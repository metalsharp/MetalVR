// Configuration reads shared by wired Lighthouse devices and Watchman radio receivers.
#pragma once

#include <atomic>
#include <chrono>
#include <thread>
#include <utility>

#include "lighthouse_protocol.h"

namespace metalvr::lighthouse {

// hid::getFeature already retries USB pipe stalls immediately. A Watchman receiver may also need time to
// fetch the report over the radio. Bound each report separately, then back off between full config reads.
constexpr auto kRadioRetry = std::chrono::milliseconds(20);
constexpr int kStallsBeforePause = 6;
constexpr auto kRadioPause = std::chrono::seconds(1);
constexpr auto kReportTimeout = std::chrono::seconds(4);
constexpr auto kConfigRetry = std::chrono::seconds(2);
constexpr auto kUnknownModelRetry = std::chrono::seconds(30);
constexpr auto kStopPoll = std::chrono::milliseconds(100);

template <typename Read>
size_t retryRadioFeature(Read read, const std::atomic<bool> &stop) {
  const auto deadline = std::chrono::steady_clock::now() + kReportTimeout;
  for (int failures = 1; !stop && std::chrono::steady_clock::now() < deadline; ++failures) {
    if (const size_t n = read())
      return n;
    std::this_thread::sleep_for(failures % kStallsBeforePause == 0 ? kRadioPause : kRadioRetry);
  }
  return 0;
}

enum class ConfigError { None, NoAnswer, MissingChunk, BadChunk, UnpackFailed, ParseFailed };

struct ConfigRead {
  ConfigError error;
  std::string json{};
};

template <typename GetFeature>
ConfigRead readConfig(GetFeature getFeature) {
  uint8_t report[64];
  if (!getFeature(kConfigStartReport, report, sizeof(report)))
    return {ConfigError::NoAnswer};
  ConfigAssembler assembler;
  for (int i = 0; i < 512 && !assembler.done(); ++i) {
    const size_t n = getFeature(kConfigReadReport, report, sizeof(report));
    if (!n)
      return {ConfigError::MissingChunk};
    if (!assembler.add(report, n))
      return {ConfigError::BadChunk};
  }
  if (auto json = assembler.json())
    return {ConfigError::None, std::move(*json)};
  return {ConfigError::UnpackFailed};
}

} // namespace metalvr::lighthouse
