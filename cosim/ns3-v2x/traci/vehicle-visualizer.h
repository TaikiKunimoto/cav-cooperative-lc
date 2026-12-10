// Stub for porting VaN3Twin traci-client to another ns-3 tree: the web vehicle
// visualizer is not available, so the client never sees a connected one.
#ifndef VEHICLE_VISUALIZER_STUB_H
#define VEHICLE_VISUALIZER_STUB_H

#include "ns3/object.h"

#include <string>

namespace ns3
{
class vehicleVisualizer : public Object
{
  public:
    int sendMapDraw(double, double)
    {
        return 0;
    }

    int sendObjectUpdate(std::string, double, double)
    {
        return 0;
    }

    int sendObjectUpdate(std::string, double, double, double)
    {
        return 0;
    }

    int terminateServer()
    {
        return 0;
    }

    bool isConnected()
    {
        return false;
    }
};
} // namespace ns3

#endif
