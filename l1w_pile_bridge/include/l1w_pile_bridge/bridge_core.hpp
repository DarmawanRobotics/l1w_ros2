#pragma once

// The bridge's logic without sockets and without the vendor's pile SDK: which datagrams it
// accepts, what it answers, when it sends the dog state to the pile, what it reports.

#include <cstdint>
#include <optional>
#include <string>
#include <utility>

#include "l1w_pile_bridge/protocol.hpp"

namespace l1w_pile_bridge
{

/// One reading of the pile, the fields of the vendor's charge_pile_status_t that matter.
struct PileReading
{
  bool charge_pin{false};    ///< charging
  bool contact_neg{false};   ///< cmin_status
  bool contact_pos{false};   ///< cplus_status
  bool light{false};         ///< led
  std::uint16_t tag_id{0};
};

/// What the pile needs from the bridge: its link, its latest reading, the dog state.
class PileBackend
{
public:
  virtual ~PileBackend() = default;
  /// True while the pile's Bluetooth heartbeat is there.
  virtual bool connected() = 0;
  /// A new reading since the last call, if there is one.
  virtual std::optional<PileReading> poll() = 0;
  /// Send the dog state to the pile.
  virtual void send(DogState state) = 0;
};

class BridgeCore
{
public:
  /// `driver_ip`: the only sender whose commands are taken; `repeat_s`: the dog state goes to
  /// the pile again every repeat_s (the vendor's tools repeat it every second).
  explicit BridgeCore(std::string driver_ip, double repeat_s = 1.0)
  : driver_ip_(std::move(driver_ip)), repeat_s_(repeat_s) {}

  /// A datagram from `src_ip`: the ack to send back, or none (not from the driver: ignored).
  std::optional<std::string> on_datagram(const std::string & src_ip, const std::string & payload)
  {
    if (src_ip != driver_ip_) {
      return std::nullopt;
    }
    Ack ack;
    const auto obj = json::parse(payload);
    if (!obj) {
      ack.error = "not a JSON object";
      ack.dog_state = desired_ ? to_string(*desired_) : "";
      return encode_ack(ack);
    }
    ack.id = static_cast<std::uint32_t>(json::get_number(*obj, "id").value_or(0.0));
    const auto text = json::get_string(*obj, "dog_state");
    const auto state = text ? parse_dog_state(*text) : std::nullopt;
    if (!state) {
      ack.error = "dog_state must be returning, lying_down or unknown";
    } else {
      if (desired_ != state) {
        desired_ = state;
        due_now_ = true;
      }
      ack.ok = true;
    }
    ack.dog_state = desired_ ? to_string(*desired_) : "";
    return encode_ack(ack);
  }

  /// The dog state to send to the pile at `now_s`: at once after a change, then every repeat_s.
  std::optional<DogState> due(double now_s)
  {
    if (!desired_) {
      return std::nullopt;
    }
    if (due_now_ || now_s - last_sent_s_ >= repeat_s_) {
      due_now_ = false;
      last_sent_s_ = now_s;
      return desired_;
    }
    return std::nullopt;
  }

  /// Take the pile's link and, when there is one, a new reading.
  void update_pile(bool connected, const std::optional<PileReading> & reading)
  {
    connected_ = connected;
    if (reading) {
      reading_ = *reading;
    }
  }

  /// The state message for the driver; without the pile's link nothing charges or touches.
  std::string state_message()
  {
    PileState s;
    s.seq = ++seq_;
    s.connected = connected_;
    if (connected_) {
      s.charging = reading_.charge_pin;
      s.contact_neg = reading_.contact_neg;
      s.contact_pos = reading_.contact_pos;
      s.light = reading_.light;
    }
    s.tag_id = reading_.tag_id;
    s.dog_state = desired_;
    return encode_state(s);
  }

  std::optional<DogState> desired() const {return desired_;}

private:
  std::string driver_ip_;
  double repeat_s_;
  std::optional<DogState> desired_;
  bool due_now_{false};
  double last_sent_s_{0.0};
  bool connected_{false};
  PileReading reading_;
  std::uint32_t seq_{0};
};

/// A pile without hardware, for tests and for trying the driver: it charges `charge_delay_s`
/// after lying_down, lights up on returning.
class FakePile : public PileBackend
{
public:
  explicit FakePile(double charge_delay_s = 2.0)
  : charge_delay_s_(charge_delay_s) {}

  void set_time(double now_s) {now_s_ = now_s;}
  bool connected() override {return true;}

  std::optional<PileReading> poll() override
  {
    PileReading r;
    r.tag_id = 1;
    r.light = state_ == DogState::kReturning;
    const bool down = state_ == DogState::kLyingDown;
    r.contact_neg = down;
    r.contact_pos = down;
    r.charge_pin = down && (now_s_ - since_s_) >= charge_delay_s_;
    return r;
  }

  void send(DogState state) override
  {
    if (state != state_) {
      state_ = state;
      since_s_ = now_s_;
    }
  }

private:
  double charge_delay_s_;
  double now_s_{0.0};
  double since_s_{0.0};
  DogState state_{DogState::kUnknown};
};

}  // namespace l1w_pile_bridge
