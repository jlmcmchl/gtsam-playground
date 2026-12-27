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

// Records gtsam-node's NT inputs and outputs on the coprocessor, so a real
// robot run can be replayed with nt-replay. It runs next to the node as a
// second NT client and sees the same traffic, so it can record when each value
// arrived, which a log on the robot can't. See tools/README.md.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <format>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <print>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <wpi/datalog/DataLogBackgroundWriter.hpp>
#include <wpi/nt/MultiSubscriber.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/NetworkTableListener.hpp>
#include <wpi/nt/ntcore_cpp.hpp>
#include <wpi/util/Synchronization.hpp>
#include <wpi/util/json.hpp>

#include "config.h"

namespace fs = std::filesystem;

namespace {

std::atomic<bool> gStop{false};

struct Options {
  std::string config; // the node's config; root table and server from it
  std::string dir = "logs";
  bool photon = false; // also record /photonvision/ (raw pipeline results)
  uint64_t maxBytes = 4ull << 30;  // delete the oldest logs past this
  std::vector<std::string> attach; // text files to store in each log
  unsigned int port = wpi::nt::NetworkTableInstance::DEFAULT_PORT;
};

std::optional<std::string> ReadFile(const std::string &path) {
  std::ifstream f{path, std::ios::binary};
  if (!f) {
    return std::nullopt;
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

// Same as ntcore's own data logger, so nt-replay reads the properties back
void Append(wpi::log::DataLog &log, int entry, const wpi::nt::Value &v,
            int64_t time) {
  switch (v.type()) {
  case NT_BOOLEAN:
    log.AppendBoolean(entry, v.GetBoolean(), time);
    break;
  case NT_INTEGER:
    log.AppendInteger(entry, v.GetInteger(), time);
    break;
  case NT_FLOAT:
    log.AppendFloat(entry, v.GetFloat(), time);
    break;
  case NT_DOUBLE:
    log.AppendDouble(entry, v.GetDouble(), time);
    break;
  case NT_STRING:
    log.AppendString(entry, v.GetString(), time);
    break;
  case NT_RAW: {
    const auto raw = v.GetRaw();
    log.AppendRaw(entry, {raw.data(), raw.size()}, time);
    break;
  }
  case NT_BOOLEAN_ARRAY:
    log.AppendBooleanArray(entry, v.GetBooleanArray(), time);
    break;
  case NT_INTEGER_ARRAY:
    log.AppendIntegerArray(entry, v.GetIntegerArray(), time);
    break;
  case NT_FLOAT_ARRAY:
    log.AppendFloatArray(entry, v.GetFloatArray(), time);
    break;
  case NT_DOUBLE_ARRAY:
    log.AppendDoubleArray(entry, v.GetDoubleArray(), time);
    break;
  case NT_STRING_ARRAY:
    log.AppendStringArray(entry, v.GetStringArray(), time);
    break;
  default:
    break;
  }
}

// One log file. Each received value is written twice:
//   NT:<topic>         the value, at value.time(): the stamp the node sees,
//                      already moved onto this machine's clock by ntcore
//   NTarrival:<topic>  int64 = that stamp, at the time it arrived here
// nt-replay pairs them on (topic, stamp) to replay with the measured timing.
class LogFile {
public:
  LogFile(const std::string &dir, const std::string &name)
      : m_log{dir, name, 0.25} {}
  // No Stop(): it closes the file without writing what is still buffered, and
  // the writer's destructor flushes before closing

  void Value(const wpi::nt::TopicInfo &topic, const wpi::nt::Value &v,
             int64_t arrival) {
    auto [it, added] = m_entries.try_emplace(topic.topic);
    if (added) {
      const auto metadata =
          std::format(R"({{"properties":{},"source":"NT"}})", topic.properties);
      // wpilog spells NT's int types int64, as ntcore's own logger does
      const auto type = topic.type_str == "int"     ? "int64"
                        : topic.type_str == "int[]" ? "int64[]"
                                                    : topic.type_str;
      it->second = {m_log.Start("NT:" + topic.name, type, metadata),
                    m_log.Start("NTarrival:" + topic.name, "int64")};
    }
    Append(m_log, it->second.first, v, v.time());
    m_log.AppendInteger(it->second.second, v.time(), arrival);
  }

  void Integer(const std::string &name, int64_t value, int64_t time) {
    m_log.AppendInteger(Entry(name, "int64"), value, time);
  }
  void String(const std::string &name, std::string_view value, int64_t time) {
    m_log.AppendString(Entry(name, "string"), value, time);
  }
  void SetFilename(std::string_view name) { m_log.SetFilename(name); }

private:
  int Entry(const std::string &name, std::string_view type) {
    auto [it, added] = m_named.try_emplace(name);
    if (added) {
      it->second = m_log.Start(name, type);
    }
    return it->second;
  }

  wpi::log::DataLogBackgroundWriter m_log;
  std::map<NT_Topic, std::pair<int, int>> m_entries;
  std::map<std::string, int> m_named;
};

std::string Stamp() {
  const auto now = std::time(nullptr);
  std::tm tm{};
#ifdef _WIN32
  localtime_s(&tm, &now);
#else
  localtime_r(&now, &tm);
#endif
  char buf[32];
  std::strftime(buf, sizeof buf, "%Y%m%d_%H%M%S", &tm);
  return buf;
}

// Keep the newest gtsam_*.wpilog files under the cap; `keep` is never removed
void Prune(const std::string &dir, uint64_t maxBytes, const fs::path &keep) {
  std::vector<std::pair<fs::file_time_type, fs::path>> logs;
  uint64_t total = 0;
  std::error_code ec;
  for (const auto &f : fs::directory_iterator{dir, ec}) {
    const auto name = f.path().filename().string();
    if (f.is_regular_file() && name.starts_with("gtsam_") &&
        name.ends_with(".wpilog")) {
      logs.emplace_back(f.last_write_time(), f.path());
      total += f.file_size();
    }
  }
  std::sort(logs.begin(), logs.end());
  for (const auto &[time, path] : logs) {
    if (total <= maxBytes) {
      break;
    }
    if (path.filename() == keep.filename()) {
      continue;
    }
    const auto size = fs::file_size(path, ec);
    if (fs::remove(path, ec)) {
      std::println("removed {} to stay under the size cap", path.string());
      total -= size;
    }
  }
}

struct Last {
  wpi::nt::TopicInfo topic;
  wpi::nt::Value value;
  int64_t arrival;
};

class Recorder {
public:
  Recorder(Options opts, std::string root)
      : m_opts{std::move(opts)}, m_root{std::move(root)} {}

  void Connected() { Open(""); }
  void Disconnected() {
    m_file.reset();
    m_match.clear();
    m_last.clear(); // the server resends current values on reconnect
  }

  void Value(const wpi::nt::TopicInfo &topic, const wpi::nt::Value &v,
             int64_t arrival) {
    m_last[topic.topic] = {topic, v, arrival};
    if (!m_file) {
      return;
    }
    m_file->Value(topic, v, arrival);
    if (topic.name.starts_with("/FMSInfo/")) {
      MatchChanged();
    }
  }

  void TimeSync(int64_t offset, int64_t rtt2, int64_t now) {
    if (m_file) {
      // server time = local time + offset (ns); maps this log onto the Rio's
      m_file->Integer("recorder/server_time_offset", offset, now);
      if (rtt2 >= 0) {
        m_file->Integer("recorder/rtt2", rtt2, now);
      }
    }
  }

private:
  void Open(const std::string &suffix) {
    std::error_code ec;
    fs::create_directories(m_opts.dir, ec);
    const auto name = std::format("gtsam_{}{}.wpilog", Stamp(), suffix);
    m_file.reset(); // flush and close the previous file first
    m_file = std::make_unique<LogFile>(m_opts.dir, name);
    m_name = name;
    std::println("recording to {}/{}", m_opts.dir, name);
    const int64_t now = wpi::nt::Now();
    m_file->String("recorder/root", m_root, now);
    m_file->String("recorder/config", ReadFile(m_opts.config).value_or(""),
                   now);
    for (const auto &path : m_opts.attach) {
      m_file->String("recorder/attach/" + fs::path{path}.filename().string(),
                     ReadFile(path).value_or("<unreadable>"), now);
    }
    // The tag layout and other retained values were sent once, before this
    // file existed; carry the latest of each over so the file replays alone
    for (const auto &[handle, last] : m_last) {
      m_file->Value(last.topic, last.value, last.arrival);
    }
    Prune(m_opts.dir, m_opts.maxBytes, name);
  }

  // A new FMS match gets its own file, named after it
  void MatchChanged() {
    auto get = [&](std::string_view key) -> const wpi::nt::Value * {
      for (const auto &[h, last] : m_last) {
        if (last.topic.name == std::format("/FMSInfo/{}", key)) {
          return &last.value;
        }
      }
      return nullptr;
    };
    const auto *event = get("EventName");
    const auto *type = get("MatchType");
    const auto *number = get("MatchNumber");
    if (!event || !type || !number || !event->IsString() ||
        !type->IsInteger() || !number->IsInteger() ||
        number->GetInteger() == 0) {
      return;
    }
    static constexpr std::string_view kTypes[] = {"N", "P", "Q", "E"};
    const auto t = type->GetInteger();
    auto match =
        std::format("_{}_{}{}", event->GetString(),
                    t >= 0 && t < 4 ? kTypes[t] : "X", number->GetInteger());
    std::replace_if(
        match.begin(), match.end(),
        [](char c) {
          return !std::isalnum(static_cast<unsigned char>(c)) && c != '_';
        },
        '_');
    if (match == m_match) {
      return;
    }
    if (m_match.empty()) {
      // First match info on this connection: just name the file after it
      m_name = std::format("{}{}.wpilog", m_name.substr(0, m_name.size() - 7),
                           match);
      m_file->SetFilename(m_name);
      std::println("renamed to {}", m_name);
    } else {
      Open(match);
    }
    m_match = match;
  }

  Options m_opts;
  std::string m_root;
  std::unique_ptr<LogFile> m_file;
  std::string m_name, m_match;
  std::map<NT_Topic, Last> m_last;
};

int Usage() {
  std::println(stderr,
               "usage: gtsam-recorder <node-config.json> [--dir logs] "
               "[--photon] [--max-mb 4096] [--attach file]...\n"
               "Connects to the node config's ntServerURI (port GTSAM_NT_PORT, "
               "default 5810) and records\n"
               "<rootTableName>/, /.schema/, /FMSInfo/ and /gtsam_recorder/ "
               "(plus /photonvision/ "
               "with --photon) to <dir>/gtsam_*.wpilog.");
  return 2;
}

} // namespace

int main(int argc, char **argv) {
  // journald reads stdout through a pipe; don't sit on the status lines
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  // systemd stops us with SIGTERM: close the file so its tail is flushed
  std::signal(SIGTERM, [](int) { gStop = true; });
  std::signal(SIGINT, [](int) { gStop = true; });
  Options opts;
  std::vector<std::string_view> args(argv + 1, argv + argc);
  for (size_t i = 0; i < args.size(); ++i) {
    auto next = [&]() -> std::string {
      return i + 1 < args.size() ? std::string{args[++i]} : "";
    };
    if (args[i] == "--dir") {
      opts.dir = next();
    } else if (args[i] == "--photon") {
      opts.photon = true;
    } else if (args[i] == "--max-mb") {
      opts.maxBytes = std::stoull(next()) << 20;
    } else if (args[i] == "--attach") {
      opts.attach.push_back(next());
    } else if (args[i].starts_with("-") || !opts.config.empty()) {
      return Usage();
    } else {
      opts.config = args[i];
    }
  }
  if (opts.config.empty() || opts.dir.empty()) {
    return Usage();
  }
  if (const char *port = std::getenv("GTSAM_NT_PORT")) {
    opts.port = std::stoi(port);
  }

  // Only the two fields the node also takes from it; the whole file is stored
  // in each log so the run can be matched to the node's settings
  const auto text = ReadFile(opts.config);
  if (!text) {
    std::println(stderr, "can't read {}", opts.config);
    return 1;
  }
  const auto cfg = wpi::util::json::parse(*text);
  if (!cfg || !cfg->is_object() || !cfg->contains("rootTableName") ||
      !cfg->contains("ntServerURI") || !cfg->at("rootTableName").is_string() ||
      !cfg->at("ntServerURI").is_string()) {
    std::println(stderr, "{} has no rootTableName / ntServerURI", opts.config);
    return 1;
  }
  const auto root = cfg->at("rootTableName").get_string();
  const auto server = cfg->at("ntServerURI").get_string();

  auto inst = wpi::nt::NetworkTableInstance::Create();
  // /gtsam_recorder/: robot-side extras for the recorder only (e.g. clock),
  // kept out of the root table so they don't wake the node
  std::vector<std::string> prefixList{root + "/", "/.schema/", "/FMSInfo/",
                                      "/gtsam_recorder/"};
  if (opts.photon) {
    prefixList.push_back("/photonvision/");
  }
  const std::vector<std::string_view> prefixes{prefixList.begin(),
                                               prefixList.end()};
  // Same subscription period as gtsam-node's inputs (the server batches what
  // it sends us by it), so our NTarrival times match the node's to within
  // that period
  wpi::nt::MultiSubscriber sub{
      inst,
      prefixes,
      {.periodic = kNtPeriodic, .sendAll = true, .keepDuplicates = true}};
  wpi::nt::NetworkTableListenerPoller poller{inst};
  poller.AddListener(sub, wpi::nt::EventFlags::VALUE_ALL);
  poller.AddConnectionListener(false);
  poller.AddTimeSyncListener(false);

  inst.SetServer(server.c_str(), opts.port);
  inst.StartClient("gtsam-recorder");
  std::println("recording {} from {}:{} into {}", root, server, opts.port,
               opts.dir);

  Recorder rec{opts, root};
  std::map<NT_Topic, wpi::nt::TopicInfo> topics;
  auto lastSync = std::chrono::steady_clock::now();
  while (!gStop) {
    bool timedOut = false;
    wpi::util::WaitForObject(poller.GetHandle(), 1.0, &timedOut);
    // Everything in this batch arrived by now; the poller wakes as soon as a
    // value is queued, so this is within the wakeup latency of the node's
    const int64_t arrival = wpi::nt::Now();
    for (const auto &ev : poller.ReadQueue()) {
      if (const auto *v = ev.GetValueEventData()) {
        auto it = topics.find(v->topic);
        if (it == topics.end()) {
          it = topics.emplace(v->topic, wpi::nt::GetTopicInfo(v->topic)).first;
        }
        rec.Value(it->second, v->value, arrival);
      } else if (const auto *c = ev.GetConnectionInfo()) {
        if (ev.Is(wpi::nt::EventFlags::CONNECTED)) {
          std::println("connected to {}", c->remote_ip);
          rec.Connected();
        } else {
          std::println("disconnected");
          rec.Disconnected();
          topics.clear(); // properties may differ after the robot restarts
        }
      } else if (const auto *t = ev.GetTimeSyncEventData()) {
        if (t->valid) {
          rec.TimeSync(t->serverTimeOffset, t->rtt2, arrival);
        }
      }
    }
    // The offset drifts between sync events; sample it every second too
    if (std::chrono::steady_clock::now() - lastSync >=
        std::chrono::seconds{1}) {
      lastSync = std::chrono::steady_clock::now();
      if (const auto offset = inst.GetServerTimeOffset()) {
        rec.TimeSync(*offset, -1, wpi::nt::Now());
      }
    }
  }
  std::println("stopping");
  rec.Disconnected(); // closes the file
  return 0;
}
