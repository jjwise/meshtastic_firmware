#pragma once

#include <Arduino.h>

#include <array>
#include <vector>

#include "IrrigationConfig.h"
#include "IrrigationCommandStore.h"
#include "IrrigationGatewayStore.h"
#include "IrrigationMotionDetector.h"
#include "IrrigationMqttUplink.h"
#include "IrrigationPacketCodec.h"

/**
 * Isolated irrigation module intended for Meshtastic fork integration.
 *
 * Integration points expected from Meshtastic core:
 * - call begin() once config is available
 * - call tick(now_ms) from scheduler
 * - call on_packet_rx(...) on irrigation port packets
 * - call on_sensor_sample(...) when new GNSS/IMU sample is available
 * - consume queued outbound packets via pop_next_mesh_tx(...)
 */
class IrrigationModule {
 public:
  IrrigationModule();

  bool begin(const IrrigationConfig &config);
  void tick(uint64_t now_ms);

  void on_sensor_sample(const IrrigationSensorSample &sample, uint64_t now_ms);
  bool on_packet_rx(const String &payload_json, uint64_t now_ms);

  bool pop_next_mesh_tx(String &payload_json, uint8_t &hop_limit);
  bool has_pending_mesh_tx() const;
  bool valve_can_idle_sleep() const;
  bool pop_config_update(IrrigationConfig &config);

 private:
  enum class EndpointLifecycleState {
    MONITORING,
    WAIT_FOR_SETTLE,
    ACQUIRE_FINAL_FIX,
    WAIT_SETTLE_CONFIRM
  };

  struct PendingMeshTx {
    String payload_json;
    uint8_t hop_limit;
  };

  struct PendingGatewayRx {
    String payload_json;
  };

  void maybe_enqueue_endpoint_event(uint64_t now_ms);
  void tick_endpoint(uint64_t now_ms);
  void tick_basic_tracker(uint64_t now_ms);
  void tick_valve_actuator(uint64_t now_ms);
  void maybe_publish_heartbeat(uint64_t now_ms);
  void process_post_motion_fix(uint64_t now_ms);
  bool handle_command(const IrrigationCommand &command, uint64_t now_ms);
  bool build_command_result_payload(const String &command_id, bool accepted, uint64_t now_ms,
                                    String &payload_json, const IrrigationCommand *prospective = nullptr);
  bool enqueue_command_result(const String &command_id, bool accepted, uint64_t now_ms);
  bool enqueue_profile_status(IrrigationPublishReason publish_reason, uint64_t now_ms);
  bool init_valve_output();
  bool set_valve_output(bool open);
  void process_gateway_commands(size_t max_messages);
  bool enqueue_event_from_sample(
      IrrigationPublishReason publish_reason,
      const IrrigationSensorSample &sample,
      bool stale,
      bool force_fix,
      bool heading_valid,
      IrrigationTimeQuality time_quality,
      uint64_t now_ms);
  bool enqueue_event_from_last_good_fix(IrrigationPublishReason publish_reason, uint64_t now_ms);
  bool sample_has_stable_fix(const IrrigationSensorSample &sample) const;
  bool sample_has_usable_fix(const IrrigationSensorSample &sample) const;
  void remember_last_good_fix(const IrrigationSensorSample &sample, uint64_t now_ms);
  void process_gateway_ingress(uint64_t now_ms, size_t max_messages);
  void flush_gateway_backlog(uint64_t now_ms, size_t max_messages);
  uint8_t compute_hop_limit(const IrrigationSensorSample &sample) const;
  IrrigationTelemetryEvent build_event(
      IrrigationPublishReason publish_reason,
      const IrrigationSensorSample &sample,
      bool stale,
      bool force_fix,
      bool heading_valid,
      IrrigationTimeQuality time_quality,
      uint64_t now_ms);

  IrrigationConfig config_;
  bool started_;
  bool has_sample_;
  bool has_last_good_fix_;
  IrrigationSensorSample last_sample_;
  IrrigationSensorSample last_good_fix_sample_;
  float last_heading_deg_;
  uint64_t last_good_fix_ms_;
  uint64_t last_heartbeat_publish_ms_;
  uint64_t last_endpoint_publish_ms_;
  uint64_t last_profile_publish_ms_;
  uint64_t valve_opened_ms_;
  uint32_t valve_open_duration_sec_;
  bool valve_open_;
  bool valve_output_ready_ = false;
  bool last_command_accepted_;
  bool config_update_pending_;
  bool command_store_ready_;
  uint64_t motion_cycle_start_ms_;
  uint64_t settle_confirm_due_ms_;
  uint32_t sequence_;
  uint64_t boot_nonce_;
  uint8_t stable_fix_sample_count_;
  EndpointLifecycleState endpoint_state_;

  IrrigationMotionDetector motion_detector_;
  IrrigationGatewayStore gateway_store_;
  IrrigationCommandStore command_store_;
  IrrigationMqttUplink mqtt_uplink_;

  std::vector<PendingMeshTx> pending_mesh_tx_;
  std::vector<PendingGatewayRx> pending_gateway_rx_;
  uint64_t last_gateway_flush_ms_;
  uint64_t last_command_issued_at_utc_ms_;
  String last_command_id_;
  std::array<String, 8> recent_close_command_ids_;
  size_t next_close_command_index_ = 0;
};
