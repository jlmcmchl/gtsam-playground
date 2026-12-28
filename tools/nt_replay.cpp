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

// Replays gtsam-node's inputs from a sim wpilog, or a robot log taken with
// gtsam-recorder, over NT in real time, as an NT server, and records the
// node's outputs. See sim/README.md and tools/README.md.

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <map>
#include <print>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include <wpi/datalog/DataLogBackgroundWriter.hpp>
#include <wpi/datalog/DataLogReader.hpp>
#include <wpi/nt/GenericEntry.hpp>
#include <wpi/nt/MultiSubscriber.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/ntcore_cpp.hpp>
#include <wpi/util/MemoryBuffer.hpp>
#include <wpi/util/json.hpp>

namespace {

struct Entry {
  std::string name, type, metadata;
};

struct Rec {
  int entry;              // log entry id
  int64_t stamp, arrival; // ns, original NT time base (2027 logs are ns)
  int rank; // send order within one sim tick: odom, then camera topics
  std::vector<uint8_t> data;
};

wpi::nt::Value MakeValue(const std::string &type, std::span<const uint8_t> d,
                         int64_t time) {
  if (type == "double") {
    double v;
    std::memcpy(&v, d.data(), sizeof v);
    return wpi::nt::Value::MakeDouble(v, time);
  }
  if (type == "string") {
    return wpi::nt::Value::MakeString(
        std::string_view{reinterpret_cast<const char *>(d.data()), d.size()},
        time);
  }
  if (type == "double[]") {
    std::vector<double> v(d.size() / sizeof(double));
    std::memcpy(v.data(), d.data(), v.size() * sizeof(double));
    return wpi::nt::Value::MakeDoubleArray(std::move(v), time);
  }
  // ponytail: everything else the node reads is struct:* (raw bytes); add
  // boolean/int64/... cases if an input ever uses them
  return wpi::nt::Value::MakeRaw(d, time);
}

} // namespace

int main(int argc, char **argv) {
  std::string in, out, root = "/gtsam_meme";
  unsigned int port = wpi::nt::NetworkTableInstance::DEFAULT_PORT;
  double speed = 1.0, startDelay = 1.0;
  bool flush = true;
  std::vector<std::string_view> args(argv + 1, argv + argc);
  for (size_t i = 0; i < args.size(); ++i) {
    auto next = [&] {
      return std::string{i + 1 < args.size() ? args[++i] : ""};
    };
    if (args[i] == "--port") {
      port = std::stoi(next());
    } else if (args[i] == "--out") {
      out = next();
    } else if (args[i] == "--root") {
      root = next();
    } else if (args[i] == "--speed") {
      speed = std::stod(next());
    } else if (args[i] == "--start-delay") {
      startDelay = std::stod(next());
    } else if (args[i] == "--no-flush") {
      flush = false;
    } else {
      in = std::string{args[i]};
    }
  }
  if (in.empty() || out.empty() || speed <= 0) {
    std::println(stderr,
                 "usage: nt-replay <in.wpilog> --port N --out <out.wpilog> "
                 "[--root /gtsam_meme] [--speed 1.0] [--start-delay 1.0] "
                 "[--no-flush]");
    return 2;
  }

  // Read the log: input topics, schemas, and the photon results and odometry
  // needed to work out when each camera frame reached the node
  auto buf = wpi::util::MemoryBuffer::GetFile(in);
  if (!buf) {
    std::println(stderr, "can't open {}", in);
    return 1;
  }
  wpi::log::DataLogReader reader{std::move(*buf)};
  if (!reader) {
    std::println(stderr, "{} is not a wpilog", in);
    return 1;
  }
  const std::string inPrefix = "NT:" + root + "/";
  std::map<int, Entry> entries;
  std::vector<Rec> recs;
  std::map<std::string, std::map<int64_t, int64_t>> photon; // cam -> cap->t
  std::vector<int64_t> odomTimes;
  // gtsam-recorder logs: topic -> stamp (us: wpilog stores us, so a record's
  // own timestamp has lost the ns the int64 kept) -> arrival times, in order
  std::map<std::string, std::map<int64_t, std::deque<int64_t>>> measured;
  std::vector<std::tuple<std::string, std::string, std::string>> schemas;
  for (const auto &r : reader) {
    if (r.IsStart()) {
      wpi::log::StartRecordData s;
      r.GetStartData(&s);
      entries[s.entry] = {std::string{s.name}, std::string{s.type},
                          std::string{s.metadata}};
      continue;
    }
    if (r.IsControl())
      continue;
    const auto it = entries.find(r.GetEntry());
    if (it == entries.end())
      continue;
    const auto &name = it->second.name;
    if (name.starts_with("NTarrival:") && it->second.type == "int64") {
      int64_t stamp;
      if (r.GetInteger(&stamp)) {
        measured[name.substr(10)][stamp / 1000].push_back(r.GetTimestamp());
      }
      continue;
    }
    if (name.starts_with("NT:/photonvision/") && name.ends_with("/rawBytes") &&
        r.GetSize() >= 16) {
      // PhotonPipelineMetadata starts with int64 sequenceID, captureTimestamp
      int64_t capNs;
      std::memcpy(&capNs, r.GetRaw().data() + 8, sizeof capNs);
      photon[name.substr(17, name.size() - 17 - 9)][capNs] = r.GetTimestamp();
    }
    if (name.starts_with("NT:/.schema/")) {
      schemas.emplace_back(name.substr(12), it->second.type,
                           std::string{r.GetRaw().begin(), r.GetRaw().end()});
      continue;
    }
    if (!name.starts_with(inPrefix) ||
        name.find("/output/") != std::string::npos) {
      continue;
    }
    if (name == inPrefix + "input/odom_twist") {
      odomTimes.push_back(r.GetTimestamp());
    }
    const auto d = r.GetRaw();
    recs.push_back({r.GetEntry(),
                    r.GetTimestamp(),
                    r.GetTimestamp(),
                    0,
                    {d.begin(), d.end()}});
  }

  // Arrival times. The sim (sim/.../Robot.java) sends a camera frame, stamped
  // with its capture time, in the first robot tick after photon published its
  // result, right after that tick's odometry. So a frame arrived with the
  // first odom_twist after its photonvision/<cam>/rawBytes record.
  // A gtsam-recorder log measured the arrivals instead; use those when present.
  std::sort(odomTimes.begin(), odomTimes.end());
  int matched = 0, unmatched = 0, fromRecorder = 0;
  for (auto &r : recs) {
    const auto &name = entries[r.entry].name;
    const auto rest = name.substr(inPrefix.size());
    const auto slash = rest.find("/input/");
    if (slash != std::string::npos && slash != 0) {
      r.rank = 1;
    }
    if (auto m = measured.find(name.substr(3)); m != measured.end()) {
      if (auto a = m->second.find(r.stamp / 1000);
          a != m->second.end() && !a->second.empty()) {
        r.arrival = a->second.front();
        a->second.pop_front();
        ++fromRecorder;
        continue;
      }
    }
    if (slash == std::string::npos || slash == 0) {
      continue; // root input: arrived when stamped
    }
    const auto &caps = photon[rest.substr(0, slash)];
    // fpgaToNt() rounds through a double; allow a few us of slop
    auto c = caps.lower_bound(r.stamp - 5000);
    if (c != caps.end() && c->first <= r.stamp + 5000) {
      auto o = std::upper_bound(odomTimes.begin(), odomTimes.end(), c->second);
      if (o != odomTimes.end()) {
        r.arrival = *o;
        ++matched;
        continue;
      }
    }
    // ponytail: no photon result to match (non-sim log); 80 ms is the median
    // capture-to-arrival delay in the sim logs
    r.arrival = r.stamp + 80'000'000;
    ++unmatched;
  }
  // Within one arrival tick: odometry first, then camera topics in stamp order
  std::stable_sort(recs.begin(), recs.end(), [](const Rec &a, const Rec &b) {
    return std::tie(a.arrival, a.rank, a.stamp) <
           std::tie(b.arrival, b.rank, b.stamp);
  });
  std::println("{} records, measured arrivals: {}, camera frames matched to "
               "photon results: {} (unmatched, +80 ms: {})",
               recs.size(), fromRecorder, matched, unmatched);

  for (size_t i = 0; i < 8 && getenv("DBG"); ++i)
    std::println("{} {} {}", entries[recs[i].entry].name,
                 recs[i].arrival - recs[0].arrival,
                 recs[i].stamp - recs[0].arrival);
  if (getenv("DBG"))
    return 0;
  auto inst = wpi::nt::NetworkTableInstance::Create();
  for (const auto &[name, type, schema] : schemas) {
    inst.AddSchema(name, type, schema);
  }
  std::map<int, wpi::nt::GenericPublisher> pubs;
  for (const auto &r : recs) {
    const auto &e = entries[r.entry];
    if (!pubs.contains(r.entry)) {
      auto props = wpi::util::json::object();
      if (auto md = wpi::util::json::parse(e.metadata);
          md && md->is_object() && md->contains("properties")) {
        props = md->at("properties");
      }
      pubs[r.entry] =
          inst.GetTopic(e.name.substr(3))
              .GenericPublishEx(e.type, props,
                                {.sendAll = true, .keepDuplicates = true});
    }
  }

  // Record everything under the root, inputs included, so stats.py can read it
  std::filesystem::path outPath{out};
  // DataLogBackgroundWriter doesn't create it and loops recreating the file
  std::filesystem::create_directories(
      std::filesystem::absolute(outPath).parent_path());
  wpi::log::DataLogBackgroundWriter log{outPath.parent_path().string(),
                                        outPath.filename().string(), 0.25};
  const auto logger = inst.StartEntryDataLog(log, root, "NT:" + root);
  // Without the schemas, AdvantageScope etc. can't decode the struct topics
  const auto schemaLogger =
      inst.StartEntryDataLog(log, "/.schema/", "NT:/.schema/");
  // The server only pulls client values (the node's outputs) it subscribes to
  const std::string_view prefixes[] = {root, "/.schema/"};
  wpi::nt::MultiSubscriber outputSub{inst, prefixes, {.sendAll = true}};
  // ponytail: no persistent topics here; the file just keeps ntcore out of cwd
  inst.StartServer(out + ".nt.json", "", "", port);
  std::println("NT server on port {}; waiting for a client", port);
  while (inst.GetConnections().empty()) {
    std::this_thread::sleep_for(std::chrono::milliseconds{50});
  }
  std::println("client connected; starting in {} s", startDelay);
  std::this_thread::sleep_for(std::chrono::duration<double>{startDelay});

  const int64_t t0 = recs.front().arrival;
  const auto wall0 = std::chrono::steady_clock::now();
  const int64_t nt0 = wpi::nt::Now(); // ns
  auto toWall = [&](int64_t ns) {
    return wall0 +
           std::chrono::duration_cast<std::chrono::steady_clock::duration>(
               std::chrono::duration<double, std::nano>{(ns - t0) / speed});
  };
  for (size_t i = 0; i < recs.size();) {
    const int64_t arrival = recs[i].arrival;
    std::this_thread::sleep_until(toWall(arrival));
    for (; i < recs.size() && recs[i].arrival == arrival; ++i) {
      const auto &r = recs[i];
      const int64_t stamp = nt0 + static_cast<int64_t>((r.stamp - t0) / speed);
      pubs[r.entry].Set(MakeValue(entries[r.entry].type, r.data, stamp));
    }
    if (flush) {
      inst.Flush(); // the sim flushed once per tick
    } else {
      // Like the rio's robot loop: hand values to the server every tick, but
      // let it send them on each client's subscription period
      inst.FlushLocal();
    }
  }
  std::println("replay done; collecting outputs for 1 s");
  std::this_thread::sleep_for(std::chrono::seconds{1});
  wpi::nt::NetworkTableInstance::StopEntryDataLog(logger);
  wpi::nt::NetworkTableInstance::StopEntryDataLog(schemaLogger);
  log.Stop();
  wpi::nt::NetworkTableInstance::Destroy(inst);
  return 0;
}
