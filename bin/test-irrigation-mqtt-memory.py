#!/usr/bin/env python3
"""Run the gateway's MQTT handlers with the pinned Arduino client and a simulated broker."""

import pathlib
import runpy
import shutil
import subprocess
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent

ARDUINO = r'''
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

using byte = uint8_t;
struct IPAddress { IPAddress(uint32_t) {} };
inline unsigned long clock_ms = 0;
inline unsigned long millis() { return clock_ms; }
inline void yield() { ++clock_ms; }

class String : public std::string {
public:
  using std::string::string;
  String(const std::string &s) : std::string(s) {}
  static inline size_t reservations = 0;
  static inline bool fail_reserve = false;
  bool reserve(unsigned int size) {
    ++reservations;
    if (fail_reserve) return false;
    std::string::reserve(size);
    return true;
  }
  bool startsWith(const String &prefix) const { return rfind(prefix, 0) == 0; }
  bool endsWith(const String &suffix) const {
    return size() >= suffix.size() && compare(size() - suffix.size(), suffix.size(), suffix) == 0;
  }
};
'''

CLIENT = r'''
#pragma once
#include "Arduino.h"

class Client {
public:
  virtual ~Client() = default;
  virtual int connect(IPAddress, uint16_t) = 0;
  virtual int connect(const char *, uint16_t) = 0;
  virtual size_t write(uint8_t) = 0;
  virtual size_t write(const uint8_t *, size_t) = 0;
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int read(uint8_t *, size_t) = 0;
  virtual int peek() = 0;
  virtual void flush() = 0;
  virtual void stop() = 0;
  virtual uint8_t connected() = 0;
  virtual operator bool() = 0;
  void setTimeout(unsigned long) {}
};
'''

HARNESS = r'''
#include "MqttClient.h"
#include <algorithm>
#include <array>
#include <cassert>
#include <deque>
#include <iostream>
#include <utility>
#include <vector>

#define ARCH_ESP32
#define IRRIGATION_ENABLE_MQTT_UPLINK
#define LOG_WARN(...) ((void)0)
#define LOG_INFO(...) ((void)0)
#define LOG_DEBUG(...) ((void)0)
constexpr int WL_CONNECTED = 3;
struct { int state = WL_CONNECTED; int status() { return state; } } WiFi;

using Bytes = std::vector<uint8_t>;

class BrokerTransport : public Client {
public:
  std::deque<uint8_t> incoming;
  std::vector<Bytes> writes;
  bool online = false;
  size_t partial_write_size = 0;
  int stop_count = 0;
  int connect(IPAddress, uint16_t) override { return connect("", 1883); }
  int connect(const char *, uint16_t) override {
    online = true;
    feed({0x20, 2, 0, 0});
    return true;
  }
  void feed(const Bytes &bytes) { incoming.insert(incoming.end(), bytes.begin(), bytes.end()); }
  void publish(uint16_t id, const String &payload, const String &topic = "farm/f/nodes/n/commands",
               bool retained = false, size_t trim = 0) {
    Bytes bytes{static_cast<uint8_t>(retained ? 0x33 : 0x32)};
    size_t length = 4 + topic.size() + payload.size();
    do {
      uint8_t base = length & 0x7F;
      length >>= 7;
      bytes.push_back(length ? base | 0x80 : base);
    } while (length);
    bytes.push_back(topic.size() >> 8);
    bytes.push_back(topic.size() & 0xFF);
    bytes.insert(bytes.end(), topic.begin(), topic.end());
    bytes.push_back(id >> 8);
    bytes.push_back(id & 0xFF);
    bytes.insert(bytes.end(), payload.begin(), payload.end() - trim);
    feed(bytes);
  }
  size_t write(uint8_t value) override { return write(&value, 1); }
  size_t write(const uint8_t *data, size_t size) override {
    if (!online) return 0;
    const bool complete = size != partial_write_size;
    writes.emplace_back(data, data + (complete ? size : size - 1));
    if (size == 4 && data[0] == 0x62) {
      feed({0x70, 2, data[2], data[3]});  // Finish a telemetry QoS 2 exchange.
    }
    return complete ? size : size - 1;
  }
  unsigned pubacks(uint16_t id) const {
    const Bytes frame{0x40, 2, static_cast<uint8_t>(id >> 8), static_cast<uint8_t>(id)};
    return std::count(writes.begin(), writes.end(), frame);
  }
  int available() override { return online ? incoming.size() : 0; }
  int read() override {
    if (!available()) return -1;
    int byte = incoming.front();
    incoming.pop_front();
    return byte;
  }
  int read(uint8_t *data, size_t size) override {
    size_t count = 0;
    while (count < size && available()) data[count++] = read();
    return count;
  }
  int peek() override { return available() ? incoming.front() : -1; }
  void flush() override {}
  void stop() override { ++stop_count; online = false; incoming.clear(); }
  uint8_t connected() override { return online; }
  operator bool() override { return online; }
};

class IrrigationMqttUplink {
public:
  MqttClient *mqtt_client_ = nullptr;
  struct {
    String farm_id = "f", mqtt_client_id = "gateway", mqtt_username, mqtt_password;
  } config_;
  struct ReceivedCommand { String topic; String payload; };
  std::array<ReceivedCommand, 4> received_commands_;
  size_t command_head_ = 0, command_count_ = 0;
  bool command_subscription_active_ = false;
  bool is_connected() { return mqtt_client_ && mqtt_client_->connected(); }
  void configure_transport();
  bool publish_payload(const String &, const String &, uint8_t, uint64_t);
  bool pop_received_command(String &, String &);
  bool ensure_command_subscription();
  void receive_command_message(int);
};
'''

TEST = r'''
struct Fixture {
  BrokerTransport broker;
  MqttClient mqtt{broker};
  IrrigationMqttUplink uplink;
  Fixture() {
    uplink.mqtt_client_ = &mqtt;
    mqtt.setCleanSession(false);
    uplink.configure_transport();
    assert(mqtt.connect("broker", 1883));
    assert(broker.writes.size() == 1 && broker.writes.front()[0] == 0x10);
    assert((broker.writes.front()[9] & 0x02) != 0); // CONNECT clean-session bit
    broker.writes.clear();
  }
  void expect_command(const String &expected) {
    String topic, payload;
    assert(uplink.pop_received_command(topic, payload));
    assert(topic == "farm/f/nodes/n/commands" && payload == expected);
  }
  void expect_empty() {
    String topic, payload;
    assert(!uplink.pop_received_command(topic, payload));
  }
};

void test_interleaved_commands() {
  Fixture f;
  f.broker.publish(41, "before-suback");
  f.broker.feed({0x90, 3, 0, 1, 1});
  assert(f.uplink.ensure_command_subscription());
  f.expect_command("before-suback");
  assert(f.broker.pubacks(41) == 1);
  f.broker.publish(42, "before-telemetry-puback");
  f.broker.feed({0x40, 2, 0, 2});
  assert(f.uplink.publish_payload("telemetry", "report", 1, 0));
  f.expect_command("before-telemetry-puback");
  assert(f.broker.pubacks(42) == 1);
  f.expect_empty();
}

void test_incoming_limits() {
  Fixture f;
  for (int id = 1; id <= 5; ++id) f.broker.publish(id, String(id, 'x'));
  f.mqtt.poll();
  for (int id = 1; id <= 5; ++id) assert(f.broker.pubacks(id) == 1);
  for (int id = 1; id <= 4; ++id) f.expect_command(String(id, 'x'));
  f.expect_empty(); // Capacity is four. Excess deliveries are drained to release the broker's queue.

  f.broker.publish(6, "retained", "farm/f/nodes/n/commands", true);
  f.broker.publish(7, "wrong topic", "unrelated/topic");
  f.broker.publish(8, String(513, 'x'));
  f.broker.publish(9, "");
  f.broker.publish(10, String(512, 'x'));
  f.mqtt.poll();
  for (int id = 6; id <= 10; ++id) assert(f.broker.pubacks(id) == 1);
  f.expect_command(String(512, 'x'));
  f.expect_empty();

  f.broker.publish(11, "truncated", "farm/f/nodes/n/commands", false, 1);
  f.mqtt.poll();
  f.expect_empty();
  assert(f.broker.stop_count == 1 && f.broker.pubacks(11) == 0);

  Fixture oom;
  oom.broker.publish(12, "");
  oom.broker.publish(13, "memory");
  String::fail_reserve = true;
  oom.mqtt.poll();
  String::fail_reserve = false;
  oom.expect_empty();
  assert(oom.broker.stop_count == 1 && oom.broker.pubacks(13) == 0);
}

void test_outgoing_payload() {
  const String payload(900, 'x');
  const Bytes expected(payload.begin(), payload.end());
  for (uint8_t qos = 0; qos <= 2; ++qos) {
    Fixture f;
    if (qos == 1) f.broker.feed({0x40, 2, 0, 1});
    if (qos == 2) f.broker.feed({0x50, 2, 0, 1});
    assert(f.uplink.publish_payload("telemetry", payload, qos, 0));
    assert(std::find(f.broker.writes.begin(), f.broker.writes.end(), expected) != f.broker.writes.end());
  }

  Fixture f;
  WiFi.state = 0;
  assert(!f.uplink.publish_payload("telemetry", payload, 1, 0) && f.broker.writes.empty());
  WiFi.state = WL_CONNECTED;
  assert(!f.uplink.publish_payload("telemetry", payload, 3, 0) && f.broker.writes.empty());
  f.broker.partial_write_size = payload.size();
  assert(!f.uplink.publish_payload("telemetry", payload, 1, 0) && f.broker.stop_count == 1);
  assert(!f.uplink.publish_payload("telemetry", payload, 1, 0));
  Fixture no_ack;
  assert(!no_ack.uplink.publish_payload("telemetry", payload, 1, 0));
}

int main() {
  test_interleaved_commands();
  test_incoming_limits();
  test_outgoing_payload();
  std::cout << "PASS MQTT 0.1.8: clean CONNECT, command before SUBACK/PUBACK, exactly one PUBACK, "
               "FIFO and filtering, and streamed telemetry QoS 0/1/2\n";
}
'''


def main():
    source = (ROOT / "src/modules/irrigation/IrrigationMqttUplink.cpp").read_text()
    library = ROOT / ".pio/libdeps/hwt_gw/ArduinoMqttClient/src"
    # Compile the production session setup and handlers against real MQTT parsing.
    setup = source[source.index("  mqtt_client_->setId("):
                   source.index("  native_wifi_started_ = ensure_native_wifi_started();")]
    methods = source[source.index("bool IrrigationMqttUplink::publish_payload("):
                     source.index("bool IrrigationMqttUplink::ensure_wifi_connected(")]
    patch = runpy.run_path(str(ROOT / "bin/patch-irrigation-arduino-mqtt.py"))["patch_mqtt_client"]
    with tempfile.TemporaryDirectory(prefix="irrigation-mqtt-") as temp:
        directory = pathlib.Path(temp)
        for name, content in {"Arduino.h": ARDUINO, "Client.h": CLIENT}.items():
            (directory / name).write_text(content)
        for name in ("MqttClient.cpp", "MqttClient.h"):
            shutil.copyfile(library / name, directory / name)
        mqtt_source = directory / "MqttClient.cpp"
        patch(mqtt_source)
        patched = mqtt_source.read_bytes()
        patch(mqtt_source)
        assert mqtt_source.read_bytes() == patched, "The build patch must be safe to run twice"
        test = directory / "test.cpp"
        test.write_text(HARNESS + "\nvoid IrrigationMqttUplink::configure_transport() {\n" +
                        setup + "}\n" + methods + TEST)
        binary = directory / "mqtt-test"
        subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                        "-Wno-sign-compare", "-DMQTT_CLIENT_STD_FUNCTION_CALLBACK", "-I", str(directory),
                        str(test), str(mqtt_source), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
