// Stub for porting VaN3Twin traci-client: Sionna is not available. The client
// calls updateLocationInSionna only after SetSionnaUp(), which is never called.
#ifndef SIONNA_CONNECTION_HANDLER_STUB_H
#define SIONNA_CONNECTION_HANDLER_STUB_H

#include "ns3/vector.h"

#include <string>

namespace ns3
{
inline void
updateLocationInSionna(std::string, Vector, double, Vector)
{
}
} // namespace ns3

#endif
