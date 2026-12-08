// A build without the vendor's pile SDK: only the simulated pile (--fake) is there.

#include <memory>

#include "l1w_pile_bridge/bridge_core.hpp"

namespace l1w_pile_bridge
{
bool have_vendor_backend() {return false;}

std::unique_ptr<PileBackend> make_vendor_backend() {return nullptr;}
}  // namespace l1w_pile_bridge
