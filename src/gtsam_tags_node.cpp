/*
 * MIT License
 *
 * Copyright (c) PhotonVision
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <charconv>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <memory>
#include <print>
#include <string_view>
#include <system_error>
#include <thread>

#include <wpi/math/geometry/Rotation3d.hpp>
#include <wpi/math/geometry/struct/Pose3dStruct.hpp>
#include <wpi/math/geometry/struct/Twist3dStruct.hpp>
#include <wpi/nt/DoubleArrayTopic.hpp>
#include <wpi/nt/DoubleTopic.hpp>
#include <wpi/nt/MultiSubscriber.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/NetworkTableListener.hpp>
#include <wpi/nt/StructArrayTopic.hpp>
#include <wpi/nt/StructTopic.hpp>
#include <wpi/util/Synchronization.hpp>

#include "TagDetectionStruct.h"
#include "TagModel.h"
#include "camera_listener.h"
#include "config.h"
#include "config_listener.h"
#include "data_publisher.h"
#include "gtsam_utils.h"
#include "localizer.h"
#include "localizer_runner.h"
#include "odom_listener.h"

using namespace gtsam;
using std::vector;
using namespace std::chrono_literals;

int main(int argc, char **argv) {
  std::string configPath;
  if (argc == 1) {
    configPath = "test/resources/simulator.json";
  } else if (argc == 2) {
    configPath = argv[1];
  } else {
    std::println("Got an odd number of program arguments!");
    return -1;
  }

  std::println("Loading config from: {}", configPath);
  LocalizerConfig config = ParseConfig(configPath);
  config.print("Loaded config:");

  wpi::nt::NetworkTableInstance inst =
      wpi::nt::NetworkTableInstance::GetDefault();

  inst.StopServer();
  // GTSAM_NT_PORT overrides the server port, e.g. to run several sim + node
  // pairs side by side
  unsigned int ntPort = wpi::nt::NetworkTableInstance::DEFAULT_PORT;
  if (const char *portEnv = std::getenv("GTSAM_NT_PORT")) {
    const std::string_view str{portEnv};
    int port = 0;
    const auto [end, ec] =
        std::from_chars(str.data(), str.data() + str.size(), port);
    if (ec != std::errc{} || end != str.data() + str.size() || port < 1 ||
        port > 65535) {
      std::println(stderr, "GTSAM_NT_PORT='{}' is not a port number (1-65535)",
                   str);
      return 1;
    }
    ntPort = port;
  }
  std::println("Connecting to NT server {} on port {}", config.ntServerURI,
               ntPort);
  inst.SetServer(config.ntServerURI.c_str(), ntPort);
  inst.StartClient("gtsam-meme");
  auto loopTimeMeasuredPub =
      inst.GetDoubleTopic(config.rootTableName + "/output/loop_time_ms")
          .Publish({.periodic = kNtPeriodic, .sendAll = true});
  LocalizerRunner runner(config);

  // Wake when any input under the root table changes instead of polling on a
  // fixed period. Remote-only, so our own output publishes don't wake us.
  // keepDuplicates: a stationary robot sends identical zero twists, which
  // must still wake the loop. periodic: see kNtPeriodic.
  const std::string inputPrefix = config.rootTableName + "/";
  const std::string_view prefixes[] = {inputPrefix};
  wpi::nt::MultiSubscriber inputSub{
      inst,
      prefixes,
      {.periodic = kNtPeriodic, .sendAll = true, .keepDuplicates = true}};
  wpi::nt::NetworkTableListenerPoller poller{inst};
  poller.AddListener(inputSub, wpi::nt::EventFlags::VALUE_REMOTE);

  while (true) {
    // Timeout is only a safety net; a spurious wake finds nothing and skips.
    bool timedOut = false;
    wpi::util::WaitForObject(poller.GetHandle(), 1.0, &timedOut);
    // Drain before Update() so data arriving mid-update re-signals the poller
    poller.ReadQueue();

    auto start = std::chrono::steady_clock::now();
    if (!runner.Update()) {
      continue;
    }

    const std::chrono::duration<double, std::milli> elapsed =
        std::chrono::steady_clock::now() - start;
    loopTimeMeasuredPub.Set(elapsed.count());
  }

  return 0;
}
