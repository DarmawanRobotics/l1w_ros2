#include <gtest/gtest.h>

#include <string>

#include "l1w_pile_bridge/protocol.hpp"

namespace pb = l1w_pile_bridge;

TEST(DogState, NamesRoundTrip)
{
  for (const auto s :
    {pb::DogState::kReturning, pb::DogState::kLyingDown, pb::DogState::kUnknown})
  {
    EXPECT_EQ(pb::parse_dog_state(pb::to_string(s)), s);
  }
  EXPECT_FALSE(pb::parse_dog_state("sitting").has_value());
  EXPECT_FALSE(pb::parse_dog_state("").has_value());
}

TEST(Json, ParsesAFlatObject)
{
  const auto o = pb::json::parse(
    " { \"a\" : \"x\\\"y\", \"n\": -12.5, \"t\": true, \"f\":false, \"z\": null } ");
  ASSERT_TRUE(o.has_value());
  EXPECT_EQ(pb::json::get_string(*o, "a"), std::optional<std::string>("x\"y"));
  EXPECT_EQ(pb::json::get_number(*o, "n"), std::optional<double>(-12.5));
  EXPECT_TRUE(pb::json::get_bool(*o, "t"));
  EXPECT_FALSE(pb::json::get_bool(*o, "f", true));
  EXPECT_FALSE(pb::json::get_string(*o, "z").has_value());
  EXPECT_FALSE(pb::json::get_string(*o, "missing").has_value());
}

TEST(Json, EmptyObject)
{
  const auto o = pb::json::parse("{}");
  ASSERT_TRUE(o.has_value());
  EXPECT_TRUE(o->empty());
}

TEST(Json, RejectsBrokenInput)
{
  for (const char * text : {"", "[]", "{", "{\"a\"}", "{\"a\":}", "{\"a\":1,}", "{\"a\":1 \"b\":2}",
      "{\"a\":\"open}", "not json"})
  {
    EXPECT_FALSE(pb::json::parse(text).has_value()) << text;
  }
}

TEST(State, RoundTrip)
{
  pb::PileState s;
  s.seq = 42;
  s.connected = true;
  s.charging = true;
  s.contact_neg = true;
  s.contact_pos = false;
  s.tag_id = 513;
  s.light = true;
  s.dog_state = pb::DogState::kLyingDown;
  const auto d = pb::decode_state(pb::encode_state(s));
  ASSERT_TRUE(d.has_value());
  EXPECT_EQ(d->seq, 42u);
  EXPECT_TRUE(d->connected);
  EXPECT_TRUE(d->charging);
  EXPECT_TRUE(d->contact_neg);
  EXPECT_FALSE(d->contact_pos);
  EXPECT_EQ(d->tag_id, 513);
  EXPECT_TRUE(d->light);
  EXPECT_EQ(d->dog_state, pb::DogState::kLyingDown);
}

TEST(State, NoDogStateYet)
{
  const auto d = pb::decode_state(pb::encode_state(pb::PileState{}));
  ASSERT_TRUE(d.has_value());
  EXPECT_FALSE(d->dog_state.has_value());
  EXPECT_FALSE(d->connected);
}

TEST(State, RejectsOtherTypes)
{
  EXPECT_FALSE(pb::decode_state("{\"type\":\"ack\",\"id\":1}").has_value());
  EXPECT_FALSE(pb::decode_state("{\"connected\":true}").has_value());
}

TEST(Command, Encodes)
{
  EXPECT_EQ(
    pb::encode_command({pb::DogState::kReturning, 7}), "{\"dog_state\":\"returning\",\"id\":7}");
}

TEST(Ack, RoundTrip)
{
  pb::Ack a;
  a.id = 9;
  a.ok = false;
  a.dog_state = "unknown";
  a.error = "bad \"state\"";
  const auto d = pb::decode_ack(pb::encode_ack(a));
  ASSERT_TRUE(d.has_value());
  EXPECT_EQ(d->id, 9u);
  EXPECT_FALSE(d->ok);
  EXPECT_EQ(d->dog_state, "unknown");
  EXPECT_EQ(d->error, "bad \"state\"");
}
