// The pile through the vendor's pile SDK (charge_pile_xg_lib, xg_charge_pile_sdk). Built only
// with -DCHARGE_PILE_SDK_DIR; the SDK itself is not part of this repository.
//
// Creating the SDK's ChargePile, as the vendor's tools do: it runs
// `sudo robot-launch stop arc_platform` (the platform process otherwise holds the pile's
// Bluetooth on /dev/ttyUSB0), resets the Bluetooth module through GPIO 63, and starts reading
// MAVLink at 115200 baud. It needs root.

#include <memory>
#include <optional>

#include "charge_pile.hpp"
#include "l1w_pile_bridge/bridge_core.hpp"

namespace l1w_pile_bridge
{
namespace
{
class VendorPile : public PileBackend
{
public:
  VendorPile()
  : pile_(charge_pile::ChargePile::getInstance()) {}

  bool connected() override {return pile_.isConnected();}

  std::optional<PileReading> poll() override
  {
    charge_pile::charge_pile_status_t s{};
    if (!pile_.getPileStatus(s)) {
      return std::nullopt;
    }
    PileReading r;
    r.charge_pin = s.charge_pin != 0;
    r.contact_neg = s.cmin_status != 0;
    r.contact_pos = s.cplus_status != 0;
    r.light = s.led != 0;
    r.tag_id = s.tag_id;
    return r;
  }

  void send(DogState state) override
  {
    switch (state) {
      case DogState::kReturning:
        pile_.sendDogStatus(charge_pile::DOG_RETURNING);
        break;
      case DogState::kLyingDown:
        pile_.sendDogStatus(charge_pile::DOG_LYING_DOWN);
        break;
      default:
        pile_.sendDogStatus(charge_pile::DOG_STATUS_UNKNOWN);
        break;
    }
  }

private:
  charge_pile::ChargePile & pile_;
};
}  // namespace

bool have_vendor_backend() {return true;}

std::unique_ptr<PileBackend> make_vendor_backend()
{
  return std::make_unique<VendorPile>();
}
}  // namespace l1w_pile_bridge
