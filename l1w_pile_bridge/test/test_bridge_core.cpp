#include <gtest/gtest.h>

#include <string>

#include "l1w_pile_bridge/bridge_core.hpp"

namespace pb = l1w_pile_bridge;

namespace
{
const char * kDriver = "192.168.234.234";
}

TEST(BridgeCore, IgnoresOtherSenders)
{
  pb::BridgeCore core(kDriver);
  EXPECT_FALSE(core.on_datagram("192.168.234.99", "{\"dog_state\":\"lying_down\"}").has_value());
  EXPECT_FALSE(core.desired().has_value());
  EXPECT_FALSE(core.due(0.0).has_value());
}

TEST(BridgeCore, AcceptsACommandAndAcks)
{
  pb::BridgeCore core(kDriver);
  const auto reply = core.on_datagram(kDriver, "{\"dog_state\":\"returning\",\"id\":3}");
  ASSERT_TRUE(reply.has_value());
  const auto ack = pb::decode_ack(*reply);
  ASSERT_TRUE(ack.has_value());
  EXPECT_TRUE(ack->ok);
  EXPECT_EQ(ack->id, 3u);
  EXPECT_EQ(ack->dog_state, "returning");
  EXPECT_EQ(core.desired(), pb::DogState::kReturning);
}

TEST(BridgeCore, RefusesBadCommandsAndKeepsTheState)
{
  pb::BridgeCore core(kDriver);
  core.on_datagram(kDriver, "{\"dog_state\":\"unknown\"}");
  for (const char * bad : {"{\"dog_state\":\"sit\",\"id\":4}", "{\"id\":4}", "garbage"}) {
    const auto reply = core.on_datagram(kDriver, bad);
    ASSERT_TRUE(reply.has_value()) << bad;
    const auto ack = pb::decode_ack(*reply);
    ASSERT_TRUE(ack.has_value());
    EXPECT_FALSE(ack->ok);
    EXPECT_FALSE(ack->error.empty());
    EXPECT_EQ(ack->dog_state, "unknown");
  }
  EXPECT_EQ(core.desired(), pb::DogState::kUnknown);
}

TEST(BridgeCore, SendsAtOnceThenRepeats)
{
  pb::BridgeCore core(kDriver, 1.0);
  core.on_datagram(kDriver, "{\"dog_state\":\"lying_down\"}");
  EXPECT_EQ(core.due(10.0), pb::DogState::kLyingDown);
  EXPECT_FALSE(core.due(10.5).has_value());
  EXPECT_EQ(core.due(11.0), pb::DogState::kLyingDown);
  // a new state goes out at once
  core.on_datagram(kDriver, "{\"dog_state\":\"unknown\"}");
  EXPECT_EQ(core.due(11.1), pb::DogState::kUnknown);
  // the same state again does not reset the repeat
  core.on_datagram(kDriver, "{\"dog_state\":\"unknown\"}");
  EXPECT_FALSE(core.due(11.2).has_value());
}

TEST(BridgeCore, StateMessageHidesReadingsWithoutTheLink)
{
  pb::BridgeCore core(kDriver);
  pb::PileReading r;
  r.charge_pin = true;
  r.contact_neg = true;
  r.contact_pos = true;
  r.tag_id = 5;
  core.update_pile(true, r);
  auto s = pb::decode_state(core.state_message());
  ASSERT_TRUE(s.has_value());
  EXPECT_TRUE(s->connected);
  EXPECT_TRUE(s->charging);
  EXPECT_EQ(s->tag_id, 5);
  EXPECT_EQ(s->seq, 1u);
  core.update_pile(false, std::nullopt);  // the last reading stays, but not as charging
  s = pb::decode_state(core.state_message());
  ASSERT_TRUE(s.has_value());
  EXPECT_FALSE(s->connected);
  EXPECT_FALSE(s->charging);
  EXPECT_FALSE(s->contact_pos);
  EXPECT_EQ(s->seq, 2u);
}

TEST(FakePile, ChargesAfterLyingDown)
{
  pb::FakePile pile(2.0);
  pile.set_time(0.0);
  pile.send(pb::DogState::kReturning);
  auto r = pile.poll();
  ASSERT_TRUE(r.has_value());
  EXPECT_TRUE(r->light);
  EXPECT_FALSE(r->charge_pin);
  pile.set_time(1.0);
  pile.send(pb::DogState::kLyingDown);
  pile.set_time(2.5);
  r = pile.poll();
  EXPECT_TRUE(r->contact_pos);
  EXPECT_FALSE(r->charge_pin);
  pile.set_time(3.0);
  EXPECT_TRUE(pile.poll()->charge_pin);
  pile.send(pb::DogState::kUnknown);
  EXPECT_FALSE(pile.poll()->charge_pin);
}
