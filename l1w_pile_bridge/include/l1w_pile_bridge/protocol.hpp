#pragma once

// The UDP JSON protocol between the pile bridge (on the motion computer) and l1w_driver (on the
// Jetson). One flat JSON object per datagram; no vendor code, so both sides and the tests share
// it.
//
//   bridge -> driver, 10 Hz, to <driver ip>:<state port>:
//     {"type":"pile_state","seq":12,"connected":true,"charging":false,"contact_neg":true,
//      "contact_pos":false,"tag_id":3,"light":false,"dog_state":"returning"}
//     dog_state: the state the bridge repeats to the pile, "" before the first command.
//   driver -> bridge, to <bridge ip>:<command port>:
//     {"dog_state":"returning"|"lying_down"|"unknown","id":7}   ("id" optional)
//   bridge -> driver, the answer to each command, to the sender's address:
//     {"type":"ack","id":7,"ok":true,"dog_state":"lying_down","error":""}

#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <optional>
#include <string>

namespace l1w_pile_bridge
{

/// What the dog tells the pile (the vendor's dog_status).
enum class DogState
{
  kReturning,  ///< on the way back: the pile switches its power off and its tag lights on
  kLyingDown,  ///< lying on the pile: the pile checks the contacts and charges
  kUnknown,    ///< anything else: lights and power off
};

inline const char * to_string(DogState s)
{
  switch (s) {
    case DogState::kReturning: return "returning";
    case DogState::kLyingDown: return "lying_down";
    default: return "unknown";
  }
}

inline std::optional<DogState> parse_dog_state(const std::string & s)
{
  if (s == "returning") {
    return DogState::kReturning;
  }
  if (s == "lying_down") {
    return DogState::kLyingDown;
  }
  if (s == "unknown") {
    return DogState::kUnknown;
  }
  return std::nullopt;
}

namespace json
{

/// One value of a flat JSON object: a string, a number or a boolean.
struct Value
{
  enum class Kind { kString, kNumber, kBool, kNull } kind{Kind::kNull};
  std::string str;
  double num{0.0};
  bool b{false};
};

using Object = std::map<std::string, Value>;

inline std::string quote(const std::string & s)
{
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      out += ' ';
    } else {
      out += c;
    }
  }
  return out + "\"";
}

/// Parse one flat JSON object (string, number, true/false/null values; no nesting).
inline std::optional<Object> parse(const std::string & text)
{
  std::size_t i = 0;
  const auto skip = [&] {
      while (i < text.size() && std::isspace(static_cast<unsigned char>(text[i]))) {
        ++i;
      }
    };
  const auto read_string = [&](std::string & out) -> bool {
      if (i >= text.size() || text[i] != '"') {
        return false;
      }
      ++i;
      while (i < text.size() && text[i] != '"') {
        if (text[i] == '\\') {
          ++i;
          if (i >= text.size()) {
            return false;
          }
        }
        out += text[i++];
      }
      if (i >= text.size()) {
        return false;
      }
      ++i;
      return true;
    };
  Object obj;
  skip();
  if (i >= text.size() || text[i] != '{') {
    return std::nullopt;
  }
  ++i;
  skip();
  if (i < text.size() && text[i] == '}') {
    return obj;
  }
  while (true) {
    skip();
    std::string key;
    if (!read_string(key)) {
      return std::nullopt;
    }
    skip();
    if (i >= text.size() || text[i] != ':') {
      return std::nullopt;
    }
    ++i;
    skip();
    Value v;
    if (i < text.size() && text[i] == '"') {
      v.kind = Value::Kind::kString;
      if (!read_string(v.str)) {
        return std::nullopt;
      }
    } else if (text.compare(i, 4, "true") == 0) {
      v.kind = Value::Kind::kBool;
      v.b = true;
      i += 4;
    } else if (text.compare(i, 5, "false") == 0) {
      v.kind = Value::Kind::kBool;
      i += 5;
    } else if (text.compare(i, 4, "null") == 0) {
      i += 4;
    } else {
      const char * begin = text.c_str() + i;
      char * end = nullptr;
      v.num = std::strtod(begin, &end);
      if (end == begin) {
        return std::nullopt;
      }
      v.kind = Value::Kind::kNumber;
      i += static_cast<std::size_t>(end - begin);
    }
    obj[key] = v;
    skip();
    if (i < text.size() && text[i] == ',') {
      ++i;
      continue;
    }
    if (i < text.size() && text[i] == '}') {
      return obj;
    }
    return std::nullopt;
  }
}

inline std::optional<std::string> get_string(const Object & o, const std::string & key)
{
  const auto it = o.find(key);
  if (it == o.end() || it->second.kind != Value::Kind::kString) {
    return std::nullopt;
  }
  return it->second.str;
}

inline std::optional<double> get_number(const Object & o, const std::string & key)
{
  const auto it = o.find(key);
  if (it == o.end() || it->second.kind != Value::Kind::kNumber) {
    return std::nullopt;
  }
  return it->second.num;
}

inline bool get_bool(const Object & o, const std::string & key, bool fallback = false)
{
  const auto it = o.find(key);
  if (it == o.end() || it->second.kind != Value::Kind::kBool) {
    return fallback;
  }
  return it->second.b;
}

inline const char * boolean(bool b)
{
  return b ? "true" : "false";
}

}  // namespace json

/// The pile as the bridge reports it.
struct PileState
{
  std::uint32_t seq{0};
  bool connected{false};    ///< the pile's Bluetooth heartbeat is there (vendor: within 10 s)
  bool charging{false};     ///< the pile's charging pin
  bool contact_neg{false};  ///< the negative electrode touches the dog
  bool contact_pos{false};  ///< the positive electrode touches the dog
  std::uint16_t tag_id{0};  ///< the pile's QR tag id
  bool light{false};        ///< the tag fill light
  std::optional<DogState> dog_state;  ///< what the bridge repeats to the pile (none yet)
};

inline std::string encode_state(const PileState & s)
{
  using json::boolean;
  return std::string("{\"type\":\"pile_state\",\"seq\":") + std::to_string(s.seq) +
         ",\"connected\":" + boolean(s.connected) + ",\"charging\":" + boolean(s.charging) +
         ",\"contact_neg\":" + boolean(s.contact_neg) +
         ",\"contact_pos\":" + boolean(s.contact_pos) +
         ",\"tag_id\":" + std::to_string(s.tag_id) + ",\"light\":" + boolean(s.light) +
         ",\"dog_state\":" + json::quote(s.dog_state ? to_string(*s.dog_state) : "") + "}";
}

inline std::optional<PileState> decode_state(const std::string & text)
{
  const auto o = json::parse(text);
  if (!o || json::get_string(*o, "type") != std::optional<std::string>("pile_state")) {
    return std::nullopt;
  }
  PileState s;
  s.seq = static_cast<std::uint32_t>(json::get_number(*o, "seq").value_or(0.0));
  s.connected = json::get_bool(*o, "connected");
  s.charging = json::get_bool(*o, "charging");
  s.contact_neg = json::get_bool(*o, "contact_neg");
  s.contact_pos = json::get_bool(*o, "contact_pos");
  s.tag_id = static_cast<std::uint16_t>(json::get_number(*o, "tag_id").value_or(0.0));
  s.light = json::get_bool(*o, "light");
  if (const auto d = json::get_string(*o, "dog_state")) {
    s.dog_state = parse_dog_state(*d);
  }
  return s;
}

/// A command to the bridge: the dog state to send to the pile.
struct DogCommand
{
  DogState state{DogState::kUnknown};
  std::uint32_t id{0};
};

inline std::string encode_command(const DogCommand & c)
{
  return std::string("{\"dog_state\":") + json::quote(to_string(c.state)) +
         ",\"id\":" + std::to_string(c.id) + "}";
}

/// The bridge's answer to a command.
struct Ack
{
  std::uint32_t id{0};
  bool ok{false};
  std::string dog_state;  ///< the state now repeated to the pile
  std::string error;      ///< why the command was refused
};

inline std::string encode_ack(const Ack & a)
{
  return std::string("{\"type\":\"ack\",\"id\":") + std::to_string(a.id) +
         ",\"ok\":" + json::boolean(a.ok) + ",\"dog_state\":" + json::quote(a.dog_state) +
         ",\"error\":" + json::quote(a.error) + "}";
}

inline std::optional<Ack> decode_ack(const std::string & text)
{
  const auto o = json::parse(text);
  if (!o || json::get_string(*o, "type") != std::optional<std::string>("ack")) {
    return std::nullopt;
  }
  Ack a;
  a.id = static_cast<std::uint32_t>(json::get_number(*o, "id").value_or(0.0));
  a.ok = json::get_bool(*o, "ok");
  a.dog_state = json::get_string(*o, "dog_state").value_or("");
  a.error = json::get_string(*o, "error").value_or("");
  return a;
}

}  // namespace l1w_pile_bridge
