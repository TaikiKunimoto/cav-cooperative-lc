/* -*-  Mode: C++; c-file-style: "gnu"; indent-tabs-mode:nil; -*- */
/*
 * v2-cosim: ns-3 (VaN3Twin, NR-V2X Mode 2 sidelink) side of the closed-loop co-simulation with the v2 controller.
 *
 * SUMO is started by v2 with --num-clients 2. This program connects to it as the second TraCI client (order 2),
 * mirrors every vehicle as an ns-3 node taken from a pre-allocated pool, and relays the controller's messages
 * over a separate TCP connection to v2 (the "bridge"). Once per SUMO step:
 *
 *   ns-3 -> v2:  "R <step> <m>" then m lines "<msg_id> <receiver> <latency_us>"
 *                (receptions since the previous exchange; uplink only at the RSU, downlink/v2v only at vehicles)
 *   v2 -> ns-3:  "T <step> <n>" then n lines "<msg_id> <channel> <sender> <size_bytes>"
 *                (messages v2 sends in this step; channel is uplink, downlink or v2v; sender is a vehicle or "rsu")
 *   v2 -> ns-3:  "Q" (v2 finished)
 *
 * In every step SUMO serves v2 (order 1) until v2 sends simulationStep, and only then this program. To avoid a
 * circular wait, "R s" is sent before the TraCI step that brings SUMO to step s (v2 reads it right after that step),
 * and "T s" is read after this program's TraCI queries of step s (they are answered only once v2 has finished
 * step s, i.e. after v2 has sent "T s"). With the TraciClient step at ns-3 time T (which brings SUMO to step s):
 *
 *   T - 1 us        SendRx: "R s" (receptions up to now)
 *   T               TraciClient: simulationStep, then node synchronisation and positions (TraCI queries)
 *   T + 1 us        ReadTx: "T s", transmissions start
 *   (T, T + step)   radio
 *
 * The first "R 1" is sent before SumoSetup, whose simulationStep brings SUMO to step 1.
 *
 * Every message is broadcast over the sidelink (groupcast 225.0.0.0). The RSU is one more sidelink UE at a fixed
 * position. Optionally every vehicle also sends periodic CAM-sized background packets that are not reported.
 * Free pool nodes are parked far from the road. A reused node's sidelink receivers resynchronise to each sender
 * after a gap without receptions (slRxResyncGapMs; needs cosim/ns3/lte-rlc-um.patch).
 *
 * The NR-V2X configuration follows VaN3Twin's v2v-emergencyVehicleAlert-nrv2x.cc example.
 * Requires the TraciClient attributes SumoLaunch and SumoOrder (cosim/ns3/traci-client.patch).
 */

#include "ns3/antenna-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/lte-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/nr-module.h"
#include "ns3/traci-module.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <bitset>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("V2Cosim");

namespace
{

const std::string kRsuId = "rsu";
const uint32_t kHeaderBytes = 5; // msg id (4 bytes, big endian) + kind (1 byte)

enum class MsgKind : uint8_t
{
  Uplink = 1,
  Downlink = 2,
  V2v = 3,
  Cam = 4, // background traffic, never reported to v2
};

MsgKind
ParseKind (const std::string &channel)
{
  if (channel == "uplink")
    {
      return MsgKind::Uplink;
    }
  if (channel == "downlink")
    {
      return MsgKind::Downlink;
    }
  if (channel == "v2v")
    {
      return MsgKind::V2v;
    }
  NS_FATAL_ERROR ("unknown channel from v2: '" << channel << "' (expected uplink, downlink or v2v)");
  return MsgKind::Cam; // not reached
}

void
GetSlBitmapFromString (const std::string &slBitMapString, std::vector<std::bitset<1>> &slBitMapVector)
{
  std::stringstream ss (slBitMapString);
  std::string token;
  while (std::getline (ss, token, '|'))
    {
      NS_ABORT_MSG_IF (token != "0" && token != "1", "Bit type " << token << " not valid. Valid values are: 0 and 1");
      slBitMapVector.emplace_back (token == "1" ? 1 : 0);
    }
}

} // namespace

/**
 * TCP connection to v2. v2 listens, this program connects. Line-based text.
 */
class BridgeLink
{
public:
  void
  Connect (uint16_t port, double timeoutSeconds)
  {
    const double retrySeconds = 0.2;
    double waited = 0.0;
    while (true)
      {
        m_fd = socket (AF_INET, SOCK_STREAM, 0);
        NS_ABORT_MSG_IF (m_fd < 0, "socket() failed: " << std::strerror (errno));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons (port);
        addr.sin_addr.s_addr = htonl (INADDR_LOOPBACK);
        if (connect (m_fd, reinterpret_cast<sockaddr *> (&addr), sizeof (addr)) == 0)
          {
            break;
          }
        ::close (m_fd);
        m_fd = -1;
        NS_ABORT_MSG_IF (waited >= timeoutSeconds,
                         "cannot connect to the v2 bridge on port " << port << " within " << timeoutSeconds << " s");
        usleep (static_cast<useconds_t> (retrySeconds * 1e6));
        waited += retrySeconds;
      }
    int one = 1;
    setsockopt (m_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof (one));
  }

  // false when v2 has already closed the connection (at the end of the run)
  bool
  WriteAll (const std::string &data)
  {
    size_t offset = 0;
    while (offset < data.size ())
      {
        ssize_t n = send (m_fd, data.data () + offset, data.size () - offset, MSG_NOSIGNAL);
        if (n < 0)
          {
            if (errno == EINTR)
              {
                continue;
              }
            return false;
          }
        offset += static_cast<size_t> (n);
      }
    return true;
  }

  // false on EOF or error
  bool
  ReadLine (std::string &line)
  {
    while (true)
      {
        size_t pos = m_buffer.find ('\n');
        if (pos != std::string::npos)
          {
            line = m_buffer.substr (0, pos);
            m_buffer.erase (0, pos + 1);
            return true;
          }
        char chunk[65536];
        ssize_t n = recv (m_fd, chunk, sizeof (chunk), 0);
        if (n < 0 && errno == EINTR)
          {
            continue;
          }
        if (n <= 0)
          {
            return false;
          }
        m_buffer.append (chunk, static_cast<size_t> (n));
      }
  }

  void
  Close ()
  {
    if (m_fd >= 0)
      {
        ::close (m_fd);
        m_fd = -1;
      }
  }

private:
  int m_fd{-1};
  std::string m_buffer;
};

/**
 * Sends and receives v2's messages (and optional CAM-sized background packets) for one station.
 * The station is a vehicle id, "rsu", or empty while the node is parked in the pool.
 */
class CosimApp : public Application
{
public:
  using RxCallback = std::function<void (uint32_t, MsgKind, const std::string &)>;

  static TypeId
  GetTypeId ()
  {
    static TypeId tid =
        TypeId ("ns3::V2CosimApp").SetParent<Application> ().SetGroupName ("V2Cosim").AddConstructor<CosimApp> ();
    return tid;
  }

  // groupByKind[k] is the groupcast address of MsgKind k (index 0 unused)
  void
  Setup (const std::vector<Ipv4Address> &groupByKind, uint16_t port, RxCallback onRx)
  {
    m_groupByKind = groupByKind;
    m_port = port;
    m_onRx = std::move (onRx);
  }

  void
  SetStation (const std::string &station)
  {
    m_station = station;
  }

  const std::string &
  GetStation () const
  {
    return m_station;
  }

  void
  Transmit (uint32_t msgId, MsgKind kind, uint32_t size)
  {
    if (!m_socket)
      {
        return;
      }
    std::vector<uint8_t> payload (std::max (size, kHeaderBytes), 0);
    payload[0] = static_cast<uint8_t> ((msgId >> 24) & 0xff);
    payload[1] = static_cast<uint8_t> ((msgId >> 16) & 0xff);
    payload[2] = static_cast<uint8_t> ((msgId >> 8) & 0xff);
    payload[3] = static_cast<uint8_t> (msgId & 0xff);
    payload[4] = static_cast<uint8_t> (kind);
    Ptr<Packet> packet = Create<Packet> (payload.data (), static_cast<uint32_t> (payload.size ()));
    m_socket->SendTo (packet, 0, InetSocketAddress (m_groupByKind.at (static_cast<size_t> (kind)), m_port));
  }

  void
  StartCam (Time period, uint32_t size, Time firstAfter)
  {
    m_camPeriod = period;
    m_camSize = size;
    m_camEvent.Cancel ();
    m_camEvent = Simulator::Schedule (firstAfter, &CosimApp::SendCam, this);
  }

  void
  StopCam ()
  {
    m_camEvent.Cancel ();
  }

private:
  void
  StartApplication () override
  {
    m_socket = Socket::CreateSocket (GetNode (), UdpSocketFactory::GetTypeId ());
    m_socket->Bind (InetSocketAddress (Ipv4Address::GetAny (), m_port));
    m_socket->SetRecvCallback (MakeCallback (&CosimApp::HandleRead, this));
  }

  void
  StopApplication () override
  {
    m_camEvent.Cancel ();
    if (m_socket)
      {
        m_socket->Close ();
        m_socket = nullptr;
      }
  }

  void
  SendCam ()
  {
    if (m_station.empty ())
      {
        return;
      }
    Transmit (0, MsgKind::Cam, m_camSize);
    m_camEvent = Simulator::Schedule (m_camPeriod, &CosimApp::SendCam, this);
  }

  void
  HandleRead (Ptr<Socket> socket)
  {
    Ptr<Packet> packet;
    Address from;
    while ((packet = socket->RecvFrom (from)))
      {
        if (m_station.empty () || packet->GetSize () < kHeaderBytes)
          {
            continue;
          }
        uint8_t header[kHeaderBytes];
        packet->CopyData (header, kHeaderBytes);
        uint32_t msgId = (static_cast<uint32_t> (header[0]) << 24) | (static_cast<uint32_t> (header[1]) << 16) |
                         (static_cast<uint32_t> (header[2]) << 8) | static_cast<uint32_t> (header[3]);
        m_onRx (msgId, static_cast<MsgKind> (header[4]), m_station);
      }
  }

  Ptr<Socket> m_socket;
  std::vector<Ipv4Address> m_groupByKind;
  uint16_t m_port{8000};
  RxCallback m_onRx;
  std::string m_station;
  Time m_camPeriod;
  uint32_t m_camSize{0};
  EventId m_camEvent;
};

/**
 * Node pool, vehicle <-> node mapping, and the per-step exchange with v2.
 */
class V2Cosim
{
public:
  struct Options
  {
    Time stepLength;
    Time camPeriod; // zero: no background CAMs
    uint32_t camSize;
    Time maxLatency; // receptions later than this are not reported
  };

  V2Cosim (const NodeContainer &pool, Ptr<Node> rsu, const std::vector<Ipv4Address> &groupByKind, uint16_t port,
           const Options &options)
      : m_options (options)
  {
    auto onRx = [this] (uint32_t msgId, MsgKind kind, const std::string &receiver) { OnRx (msgId, kind, receiver); };
    for (uint32_t i = 0; i < pool.GetN (); ++i)
      {
        Ptr<CosimApp> app = CreateObject<CosimApp> ();
        app->Setup (groupByKind, port, onRx);
        pool.Get (i)->AddApplication (app);
        app->SetStartTime (Seconds (0.0));
        m_apps.push_back (app);
        pool.Get (i)->GetObject<MobilityModel> ()->SetPosition (ParkingPosition (i));
      }
    for (uint32_t i = pool.GetN (); i > 0; --i)
      {
        m_free.push_back (i - 1); // hand out node 0 first
      }
    m_rsuApp = CreateObject<CosimApp> ();
    m_rsuApp->Setup (groupByKind, port, onRx);
    m_rsuApp->SetStation (kRsuId);
    rsu->AddApplication (m_rsuApp);
    m_rsuApp->SetStartTime (Seconds (0.0));
    m_rng = CreateObject<UniformRandomVariable> ();
  }

  BridgeLink &
  Link ()
  {
    return m_link;
  }

  Ptr<Node>
  Include (const std::string &vehicleId)
  {
    NS_ABORT_MSG_IF (m_free.empty (), "node pool exhausted (" << m_apps.size () << " nodes); raise --poolSize");
    uint32_t index = m_free.back ();
    m_free.pop_back ();
    m_index[vehicleId] = index;
    Ptr<CosimApp> app = m_apps[index];
    app->SetStation (vehicleId);
    if (m_options.camPeriod.IsStrictlyPositive ())
      {
        Time phase = NanoSeconds (static_cast<int64_t> (m_rng->GetValue (0.0, m_options.camPeriod.GetNanoSeconds ())));
        app->StartCam (m_options.camPeriod, m_options.camSize, phase);
      }
    m_maxInUse = std::max<uint32_t> (m_maxInUse, static_cast<uint32_t> (m_apps.size () - m_free.size ()));
    return app->GetNode ();
  }

  void
  Exclude (Ptr<Node> node, const std::string &vehicleId)
  {
    auto it = m_index.find (vehicleId);
    if (it == m_index.end ())
      {
        return;
      }
    uint32_t index = it->second;
    m_apps[index]->SetStation ("");
    m_apps[index]->StopCam ();
    node->GetObject<MobilityModel> ()->SetPosition (ParkingPosition (index));
    m_free.push_back (index);
    m_index.erase (it);
  }

  // "R s": receptions since the previous block, before the TraCI step that brings SUMO to step s
  void
  SendRx ()
  {
    ++m_rxStep;
    std::ostringstream out;
    out << "R " << m_rxStep << " " << m_rxLines.size () << "\n";
    for (const auto &line : m_rxLines)
      {
        out << line << "\n";
      }
    m_rxReported += m_rxLines.size ();
    m_rxLines.clear ();
    m_link.WriteAll (out.str ()); // fails only after v2 has finished; its "Q" is still readable
  }

  void
  SendRxEveryStep ()
  {
    if (!m_finishReason.empty ())
      {
        return;
      }
    SendRx ();
    Simulator::Schedule (m_options.stepLength, &V2Cosim::SendRxEveryStep, this);
  }

  // "T s": v2's transmissions of step s, after this program's TraCI queries of step s
  void
  ReadTx ()
  {
    std::string line;
    if (!m_link.ReadLine (line))
      {
        Finish ("the bridge was closed by v2");
        return;
      }
    if (line == "Q")
      {
        Finish ("v2 finished");
        return;
      }
    ++m_txStep;
    std::istringstream head (line);
    std::string tag;
    uint64_t step = 0;
    size_t count = 0;
    head >> tag >> step >> count;
    NS_ABORT_MSG_IF (tag != "T" || head.fail (), "unexpected line from v2: '" << line << "' (expected 'T <step> <n>')");
    NS_ABORT_MSG_IF (step != m_txStep, "step mismatch with v2: v2 sent " << step << ", ns-3 expected " << m_txStep);
    for (size_t i = 0; i < count; ++i)
      {
        NS_ABORT_MSG_IF (!m_link.ReadLine (line), "the bridge was closed in the middle of step " << m_txStep);
        std::istringstream fields (line);
        uint32_t msgId = 0;
        std::string channel;
        std::string sender;
        uint32_t size = 0;
        fields >> msgId >> channel >> sender >> size;
        NS_ABORT_MSG_IF (fields.fail (), "unexpected transmission line from v2: '" << line << "'");
        Ptr<CosimApp> app = FindApp (sender);
        if (!app)
          {
            ++m_unknownSender; // the vehicle has no node (should not happen: both clients see the same step)
            continue;
          }
        MsgKind kind = ParseKind (channel);
        m_sent[msgId] = Simulator::Now ();
        m_sentByKind[kind] += 1;
        app->Transmit (msgId, kind, size);
      }
    ForgetOldTransmissions ();
    if (m_txStep % 1000 == 0)
      {
        std::cout << "v2-cosim: step " << m_txStep << " (" << Simulator::Now ().GetSeconds () << " s), "
                  << m_index.size () << " vehicles, sent uplink/downlink/v2v " << CountSent (MsgKind::Uplink) << "/"
                  << CountSent (MsgKind::Downlink) << "/" << CountSent (MsgKind::V2v) << ", receptions "
                  << m_rxReported + m_rxLines.size () << ", late " << m_rxLate << std::endl;
      }
    Simulator::Schedule (m_options.stepLength, &V2Cosim::ReadTx, this);
  }

  void
  PrintSummary (std::ostream &os) const
  {
    os << "v2-cosim: steps=" << m_txStep << " sent_uplink=" << CountSent (MsgKind::Uplink)
       << " sent_downlink=" << CountSent (MsgKind::Downlink) << " sent_v2v=" << CountSent (MsgKind::V2v)
       << " receptions_reported=" << m_rxReported << " receptions_late=" << m_rxLate
       << " unknown_sender=" << m_unknownSender << " max_nodes_in_use=" << m_maxInUse << "/" << m_apps.size ()
       << " finished=" << (m_finishReason.empty () ? "no" : m_finishReason) << std::endl;
  }

private:
  static Vector
  ParkingPosition (uint32_t index)
  {
    // far from the road (path loss above maxLossDb, so the channel skips them) and apart from each other
    // (the 3GPP path loss models need a positive distance)
    return Vector (-1.0e6 - 20.0 * index, -1.0e6, 1.5);
  }

  Ptr<CosimApp>
  FindApp (const std::string &station) const
  {
    if (station == kRsuId)
      {
        return m_rsuApp;
      }
    auto it = m_index.find (station);
    return it == m_index.end () ? nullptr : m_apps[it->second];
  }

  void
  OnRx (uint32_t msgId, MsgKind kind, const std::string &receiver)
  {
    bool atRsu = receiver == kRsuId;
    if (kind == MsgKind::Cam || (kind == MsgKind::Uplink) != atRsu)
      {
        return; // uplink matters only at the RSU, downlink and v2v only at vehicles
      }
    auto it = m_sent.find (msgId);
    if (it == m_sent.end ())
      {
        ++m_rxLate;
        return;
      }
    Time latency = Simulator::Now () - it->second;
    if (latency > m_options.maxLatency)
      {
        ++m_rxLate;
        return;
      }
    std::ostringstream line;
    line << msgId << " " << receiver << " " << latency.GetMicroSeconds ();
    m_rxLines.push_back (line.str ());
  }

  void
  ForgetOldTransmissions ()
  {
    Time now = Simulator::Now ();
    for (auto it = m_sent.begin (); it != m_sent.end ();)
      {
        it = now - it->second > m_options.maxLatency ? m_sent.erase (it) : std::next (it);
      }
  }

  uint64_t
  CountSent (MsgKind kind) const
  {
    auto it = m_sentByKind.find (kind);
    return it == m_sentByKind.end () ? 0 : it->second;
  }

  void
  Finish (const std::string &reason)
  {
    m_finishReason = reason;
    m_link.Close ();
    Simulator::Stop ();
  }

  Options m_options;
  BridgeLink m_link;
  std::vector<Ptr<CosimApp>> m_apps;
  Ptr<CosimApp> m_rsuApp;
  std::vector<uint32_t> m_free;
  std::map<std::string, uint32_t> m_index;
  Ptr<UniformRandomVariable> m_rng;
  std::unordered_map<uint32_t, Time> m_sent;
  std::map<MsgKind, uint64_t> m_sentByKind;
  std::vector<std::string> m_rxLines;
  uint64_t m_rxStep{0};
  uint64_t m_txStep{0};
  uint64_t m_rxReported{0};
  uint64_t m_rxLate{0};
  uint64_t m_unknownSender{0};
  uint32_t m_maxInUse{0};
  std::string m_finishReason;
};

int
main (int argc, char *argv[])
{
  // co-simulation
  uint16_t sumoPort = 8813;
  uint16_t bridgePort = 8814;
  double connectTimeout = 60.0;
  uint32_t poolSize = 200;
  double rsuX = 0.0;
  double rsuY = 0.0;
  double stepLength = 0.1;
  double simTime = 100000.0; // upper bound; the run ends when v2 sends "Q"
  double camHz = 0.0;        // background CAM rate per vehicle (0 = off)
  uint32_t camSize = 300;
  double maxLatencyMs = 1000.0;
  double altitude = 1.5;
  double rsuAltitude = -1.0; // negative: same as altitude
  bool perKindDestination = false;
  double maxLossDb = 150.0; // receivers beyond this path loss are skipped (parked pool nodes are far beyond it)
  std::string summaryFile;

  // NR-V2X sidelink (defaults of VaN3Twin's v2v-emergencyVehicleAlert-nrv2x example)
  Time slBearersActivationTime = Seconds (0.0);
  double centralFrequencyBandSl = 5.89e9;
  uint16_t bandwidthBandSl = 400;
  double txPower = 23;
  std::string tddPattern = "UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|";
  std::string slBitMap = "1|1|1|1|1|1|1|1|1|1";
  uint16_t numerologyBwpSl = 2;
  uint16_t slSensingWindow = 100;
  uint16_t slSelectionWindow = 5;
  uint16_t slSubchannelSize = 10;
  uint16_t slMaxNumPerReserve = 3;
  double slProbResourceKeep = 0.0;
  uint16_t slMaxTxTransNumPssch = 5;
  uint16_t reservationPeriod = 20;
  bool enableSensing = false;
  uint16_t t1 = 2;
  uint16_t t2 = 81;
  int slThresPsschRsrp = -128;
  bool enableChannelRandomness = false;
  uint16_t channelUpdatePeriod = 500;
  uint8_t mcs = 14;
  bool fading = true; // 3GPP fast fading (spectrum propagation loss); false keeps path loss only (faster)
  // a sidelink receiver that heard nothing from a sender for this long resynchronises to it (a reused pool node was
  // parked and heard nothing; without this its RLC window from the previous vehicle can discard the sender's PDUs)
  uint32_t slRxResyncGapMs = 1000;

  CommandLine cmd;
  cmd.AddValue ("sumoPort", "Port of the SUMO instance started by v2 (--num-clients 2)", sumoPort);
  cmd.AddValue ("bridgePort", "Port on which v2 listens for this program", bridgePort);
  cmd.AddValue ("connectTimeout", "Seconds to keep retrying the connections to v2 and SUMO", connectTimeout);
  cmd.AddValue ("poolSize", "Number of pre-allocated vehicle nodes (max vehicles at the same time)", poolSize);
  cmd.AddValue ("rsuX", "RSU x position in SUMO network coordinates [m]", rsuX);
  cmd.AddValue ("rsuY", "RSU y position in SUMO network coordinates [m]", rsuY);
  cmd.AddValue ("stepLength", "SUMO step length [s] (must match v2)", stepLength);
  cmd.AddValue ("simTime", "Upper bound of the simulated time [s]", simTime);
  cmd.AddValue ("camHz", "Background CAM-sized packets per vehicle and second (0 = off)", camHz);
  cmd.AddValue ("camSize", "Background packet size [bytes]", camSize);
  cmd.AddValue ("maxLatencyMs", "Receptions later than this are not reported [ms]", maxLatencyMs);
  cmd.AddValue ("altitude", "Antenna height of vehicles (and of the RSU unless rsuAltitude is given) [m]", altitude);
  cmd.AddValue ("rsuAltitude", "Antenna height of the RSU [m] (negative: same as altitude)", rsuAltitude);
  cmd.AddValue ("perKindDestination",
                "Send uplink, downlink, v2v and background messages to separate groupcast destinations, so that each "
                "kind gets its own sidelink grant (false: all kinds share one destination and one grant)",
                perKindDestination);
  cmd.AddValue ("maxLossDb", "The spectrum channel skips receivers with a larger path loss [dB]", maxLossDb);
  cmd.AddValue ("summaryFile", "Append the run summary to this file", summaryFile);
  cmd.AddValue ("slBearerActivationTime", "Sidelink bearer activation time", slBearersActivationTime);
  cmd.AddValue ("centralFrequencyBandSl", "Central frequency of the sidelink band", centralFrequencyBandSl);
  cmd.AddValue ("bandwidthBandSl", "Sidelink bandwidth [100 kHz]", bandwidthBandSl);
  cmd.AddValue ("txPower", "Total tx power [dBm]", txPower);
  cmd.AddValue ("tddPattern", "TDD pattern", tddPattern);
  cmd.AddValue ("slBitMap", "Sidelink bitmap", slBitMap);
  cmd.AddValue ("numerologyBwpSl", "Numerology of the sidelink BWP", numerologyBwpSl);
  cmd.AddValue ("slSensingWindow", "Sensing window T0 [ms]", slSensingWindow);
  cmd.AddValue ("slSelectionWindow", "T2min = slSelectionWindow * 2^numerology [slots]", slSelectionWindow);
  cmd.AddValue ("slSubchannelSize", "Subchannel size [RBs]", slSubchannelSize);
  cmd.AddValue ("slMaxNumPerReserve", "Max reserved PSCCH/PSSCH resources per SCI", slMaxNumPerReserve);
  cmd.AddValue ("slProbResourceKeep", "Probability of keeping the resource at reselection", slProbResourceKeep);
  cmd.AddValue ("slMaxTxTransNumPssch", "Max transmissions (incl. retransmissions) per PSSCH", slMaxTxTransNumPssch);
  cmd.AddValue ("ReservationPeriod", "Resource reservation period [ms]", reservationPeriod);
  cmd.AddValue ("enableSensing", "Sensing-based resource selection", enableSensing);
  cmd.AddValue ("t1", "Start of the selection window [slots]", t1);
  cmd.AddValue ("t2", "End of the selection window [slots]", t2);
  cmd.AddValue ("slThresPsschRsrp", "RSRP threshold for sensing [dBm]", slThresPsschRsrp);
  cmd.AddValue ("enableChannelRandomness", "Enable shadowing and channel updates", enableChannelRandomness);
  cmd.AddValue ("channelUpdatePeriod", "Channel update period [ms]", channelUpdatePeriod);
  cmd.AddValue ("mcs", "Sidelink MCS", mcs);
  cmd.AddValue ("fading", "3GPP fast fading on top of the path loss (false: path loss only, faster)", fading);
  cmd.AddValue ("slRxResyncGapMs", "Sidelink RLC reception resynchronises to a sender after this gap [ms] (0: never, the behaviour before 10/19)", slRxResyncGapMs);
  cmd.Parse (argc, argv);

  NS_ABORT_MSG_IF (centralFrequencyBandSl > 6e9, "centralFrequencyBandSl must be at most 6 GHz");
  NS_ABORT_MSG_IF (poolSize == 0, "poolSize must be positive");

  Config::SetDefault ("ns3::LteRlcUm::MaxTxBufferSize", UintegerValue (999999999));
  Config::SetDefault ("ns3::SpectrumChannel::MaxLossDb", DoubleValue (maxLossDb));
  Config::SetDefault ("ns3::LteRlcUm::NrSlRxResyncGap", TimeValue (MilliSeconds (slRxResyncGapMs)));

  // nodes: vehicle pool + one RSU
  NodeContainer pool;
  pool.Create (poolSize);
  Ptr<Node> rsu = CreateObject<Node> ();
  NodeContainer allSlUes;
  allSlUes.Add (pool);
  allSlUes.Add (rsu);
  MobilityHelper mobility;
  mobility.Install (allSlUes);
  rsu->GetObject<MobilityModel> ()->SetPosition (Vector (rsuX, rsuY, rsuAltitude < 0.0 ? altitude : rsuAltitude));

  // NR stack
  Ptr<NrPointToPointEpcHelper> epcHelper = CreateObject<NrPointToPointEpcHelper> ();
  Ptr<NrHelper> nrHelper = CreateObject<NrHelper> ();
  nrHelper->SetEpcHelper (epcHelper);

  BandwidthPartInfoPtrVector allBwps;
  CcBwpCreator ccBwpCreator;
  const uint8_t numCcPerBand = 1;
  CcBwpCreator::SimpleOperationBandConf bandConfSl (centralFrequencyBandSl, bandwidthBandSl, numCcPerBand,
                                                    BandwidthPartInfo::V2V_Highway);
  OperationBandInfo bandSl = ccBwpCreator.CreateOperationBandContiguousCc (bandConfSl);

  if (enableChannelRandomness)
    {
      Config::SetDefault ("ns3::ThreeGppChannelModel::UpdatePeriod", TimeValue (MilliSeconds (channelUpdatePeriod)));
      nrHelper->SetChannelConditionModelAttribute ("UpdatePeriod", TimeValue (MilliSeconds (channelUpdatePeriod)));
      nrHelper->SetPathlossAttribute ("ShadowingEnabled", BooleanValue (true));
    }
  else
    {
      Config::SetDefault ("ns3::ThreeGppChannelModel::UpdatePeriod", TimeValue (MilliSeconds (0)));
      nrHelper->SetChannelConditionModelAttribute ("UpdatePeriod", TimeValue (MilliSeconds (0)));
      nrHelper->SetPathlossAttribute ("ShadowingEnabled", BooleanValue (false));
    }

  uint8_t initFlags = NrHelper::INIT_PROPAGATION | NrHelper::INIT_CHANNEL;
  if (fading)
    {
      initFlags |= NrHelper::INIT_FADING;
    }
  nrHelper->InitializeOperationBand (&bandSl, initFlags);
  allBwps = CcBwpCreator::GetAllBwps ({bandSl});

  nrHelper->SetUeAntennaAttribute ("NumRows", UintegerValue (1));
  nrHelper->SetUeAntennaAttribute ("NumColumns", UintegerValue (2));
  nrHelper->SetUeAntennaAttribute ("AntennaElement", PointerValue (CreateObject<IsotropicAntennaModel> ()));
  nrHelper->SetUePhyAttribute ("TxPower", DoubleValue (txPower));
  nrHelper->SetUeMacAttribute ("EnableSensing", BooleanValue (enableSensing));
  nrHelper->SetUeMacAttribute ("T1", UintegerValue (static_cast<uint8_t> (t1)));
  nrHelper->SetUeMacAttribute ("T2", UintegerValue (t2));
  nrHelper->SetUeMacAttribute ("ActivePoolId", UintegerValue (0));
  nrHelper->SetUeMacAttribute ("ReservationPeriod", TimeValue (MilliSeconds (reservationPeriod)));
  nrHelper->SetUeMacAttribute ("NumSidelinkProcess", UintegerValue (4));
  nrHelper->SetUeMacAttribute ("EnableBlindReTx", BooleanValue (true));
  nrHelper->SetUeMacAttribute ("SlThresPsschRsrp", IntegerValue (slThresPsschRsrp));

  uint8_t bwpIdForGbrMcptt = 0;
  nrHelper->SetBwpManagerTypeId (TypeId::LookupByName ("ns3::NrSlBwpManagerUe"));
  nrHelper->SetUeBwpManagerAlgorithmAttribute ("GBR_MC_PUSH_TO_TALK", UintegerValue (bwpIdForGbrMcptt));
  std::set<uint8_t> bwpIdContainer;
  bwpIdContainer.insert (bwpIdForGbrMcptt);

  NetDeviceContainer allSlUesNetDevices = nrHelper->InstallUeDevice (allSlUes, allBwps);
  for (auto it = allSlUesNetDevices.Begin (); it != allSlUesNetDevices.End (); ++it)
    {
      DynamicCast<NrUeNetDevice> (*it)->UpdateConfig ();
    }

  Ptr<NrSlHelper> nrSlHelper = CreateObject<NrSlHelper> ();
  nrSlHelper->SetEpcHelper (epcHelper);
  nrSlHelper->SetSlErrorModel ("ns3::NrLteMiErrorModel");
  nrSlHelper->SetUeSlAmcAttribute ("AmcModel", EnumValue (NrAmc::ErrorModel));
  nrSlHelper->SetNrSlSchedulerTypeId (NrSlUeMacSchedulerSimple::GetTypeId ());
  nrSlHelper->SetUeSlSchedulerAttribute ("FixNrSlMcs", BooleanValue (true));
  nrSlHelper->SetUeSlSchedulerAttribute ("InitialNrSlMcs", UintegerValue (mcs));
  nrSlHelper->PrepareUeForSidelink (allSlUesNetDevices, bwpIdContainer);

  // sidelink pre-configuration
  Ptr<NrSlCommPreconfigResourcePoolFactory> ptrFactory = Create<NrSlCommPreconfigResourcePoolFactory> ();
  std::vector<std::bitset<1>> slBitMapVector;
  GetSlBitmapFromString (slBitMap, slBitMapVector);
  NS_ABORT_MSG_IF (slBitMapVector.empty (), "GetSlBitmapFromString failed to generate SL bitmap");
  ptrFactory->SetSlTimeResources (slBitMapVector);
  ptrFactory->SetSlSensingWindow (slSensingWindow);
  ptrFactory->SetSlSelectionWindow (slSelectionWindow);
  ptrFactory->SetSlFreqResourcePscch (10);
  ptrFactory->SetSlSubchannelSize (slSubchannelSize);
  ptrFactory->SetSlMaxNumPerReserve (slMaxNumPerReserve);
  LteRrcSap::SlResourcePoolNr slResourcePoolNr = ptrFactory->CreatePool ();

  LteRrcSap::SlResourcePoolConfigNr slresoPoolConfigNr;
  slresoPoolConfigNr.haveSlResourcePoolConfigNr = true;
  uint16_t poolId = 0;
  LteRrcSap::SlResourcePoolIdNr slResourcePoolIdNr;
  slResourcePoolIdNr.id = poolId;
  slresoPoolConfigNr.slResourcePoolId = slResourcePoolIdNr;
  slresoPoolConfigNr.slResourcePool = slResourcePoolNr;

  LteRrcSap::SlBwpPoolConfigCommonNr slBwpPoolConfigCommonNr;
  slBwpPoolConfigCommonNr.slTxPoolSelectedNormal[slResourcePoolIdNr.id] = slresoPoolConfigNr;

  LteRrcSap::Bwp bwp;
  bwp.numerology = numerologyBwpSl;
  bwp.symbolsPerSlots = 14;
  bwp.rbPerRbg = 1;
  bwp.bandwidth = bandwidthBandSl;

  LteRrcSap::SlBwpGeneric slBwpGeneric;
  slBwpGeneric.bwp = bwp;
  slBwpGeneric.slLengthSymbols = LteRrcSap::GetSlLengthSymbolsEnum (14);
  slBwpGeneric.slStartSymbol = LteRrcSap::GetSlStartSymbolEnum (0);

  LteRrcSap::SlBwpConfigCommonNr slBwpConfigCommonNr;
  slBwpConfigCommonNr.haveSlBwpGeneric = true;
  slBwpConfigCommonNr.slBwpGeneric = slBwpGeneric;
  slBwpConfigCommonNr.haveSlBwpPoolConfigCommonNr = true;
  slBwpConfigCommonNr.slBwpPoolConfigCommonNr = slBwpPoolConfigCommonNr;

  LteRrcSap::SlFreqConfigCommonNr slFreConfigCommonNr;
  for (const auto &id : bwpIdContainer)
    {
      slFreConfigCommonNr.slBwpList[id] = slBwpConfigCommonNr;
    }

  LteRrcSap::TddUlDlConfigCommon tddUlDlConfigCommon;
  tddUlDlConfigCommon.tddPattern = tddPattern;
  LteRrcSap::SlPreconfigGeneralNr slPreconfigGeneralNr;
  slPreconfigGeneralNr.slTddConfig = tddUlDlConfigCommon;

  LteRrcSap::SlUeSelectedConfig slUeSelectedPreConfig;
  NS_ABORT_MSG_UNLESS (slProbResourceKeep <= 1.0, "slProbResourceKeep value must be between 0 and 1");
  slUeSelectedPreConfig.slProbResourceKeep = slProbResourceKeep;
  LteRrcSap::SlPsschTxParameters psschParams;
  psschParams.slMaxTxTransNumPssch = static_cast<uint8_t> (slMaxTxTransNumPssch);
  LteRrcSap::SlPsschTxConfigList pscchTxConfigList;
  pscchTxConfigList.slPsschTxParameters[0] = psschParams;
  slUeSelectedPreConfig.slPsschTxConfigList = pscchTxConfigList;

  LteRrcSap::SidelinkPreconfigNr slPreConfigNr;
  slPreConfigNr.slPreconfigGeneral = slPreconfigGeneralNr;
  slPreConfigNr.slUeSelectedPreConfig = slUeSelectedPreConfig;
  slPreConfigNr.slPreconfigFreqInfoList[0] = slFreConfigCommonNr;
  nrSlHelper->InstallNrSlPreConfiguration (allSlUesNetDevices, slPreConfigNr);

  int64_t stream = 1;
  stream += nrHelper->AssignStreams (allSlUesNetDevices, stream);
  stream += nrSlHelper->AssignStreams (allSlUesNetDevices, stream);

  // IP stack and groupcast sidelink bearers
  InternetStackHelper internet;
  internet.Install (allSlUes);
  // destination per message kind. Shared (default): every kind goes to 225.0.0.0 / L2 id 255 and every node has one
  // transmit and one receive bearer for it, so each node holds a single sidelink grant for all its messages.
  // Per kind: uplink 225.0.0.0 / 255, downlink .1 / 256, v2v .2 / 257, background CAM .3 / 258. A node gets a transmit
  // bearer only for the kinds it sends (vehicles: uplink, v2v and CAM if camHz > 0; RSU: downlink) and a receive
  // bearer only for the kinds it uses (RSU: uplink; vehicles: downlink, v2v, CAM), so each kind a node sends has its
  // own grant. The MAC looks for resources every slot for every transmit destination, so idle bearers are not free.
  const uint32_t baseDstL2Id = 255;
  const uint32_t baseGroup = Ipv4Address ("225.0.0.0").Get ();
  std::vector<Ipv4Address> groupByKind (static_cast<size_t> (MsgKind::Cam) + 1, Ipv4Address (baseGroup));
  NetDeviceContainer vehicleDevices;
  for (uint32_t i = 0; i < poolSize; ++i)
    {
      vehicleDevices.Add (allSlUesNetDevices.Get (i));
    }
  NetDeviceContainer rsuDevices (allSlUesNetDevices.Get (poolSize));
  struct BearerSpec
  {
    MsgKind kind;
    NetDeviceContainer senders;
    NetDeviceContainer receivers;
  };
  std::vector<BearerSpec> bearers;
  if (perKindDestination)
    {
      bearers.push_back ({MsgKind::Uplink, vehicleDevices, rsuDevices});
      bearers.push_back ({MsgKind::Downlink, rsuDevices, vehicleDevices});
      bearers.push_back ({MsgKind::V2v, vehicleDevices, vehicleDevices});
      if (camHz > 0.0)
        {
          bearers.push_back ({MsgKind::Cam, vehicleDevices, vehicleDevices});
        }
      for (const auto &b : bearers)
        {
          groupByKind[static_cast<size_t> (b.kind)] = Ipv4Address (baseGroup + static_cast<uint32_t> (b.kind) - 1);
        }
    }
  else
    {
      bearers.push_back ({MsgKind::Uplink, allSlUesNetDevices, allSlUesNetDevices});
    }
  uint16_t port = 8000;
  epcHelper->AssignUeIpv4Address (allSlUesNetDevices);
  Ipv4StaticRoutingHelper ipv4RoutingHelper;
  for (uint32_t u = 0; u < allSlUes.GetN (); ++u)
    {
      Ptr<Ipv4StaticRouting> routing = ipv4RoutingHelper.GetStaticRouting (allSlUes.Get (u)->GetObject<Ipv4> ());
      routing->SetDefaultRoute (epcHelper->GetUeDefaultGatewayAddress (), 1);
    }
  for (const auto &b : bearers)
    {
      Ipv4Address group = groupByKind[static_cast<size_t> (b.kind)];
      uint32_t dstL2Id = baseDstL2Id + (group.Get () - baseGroup);
      Ptr<LteSlTft> tft =
          Create<LteSlTft> (LteSlTft::Direction::TRANSMIT, LteSlTft::CommType::GroupCast, group, dstL2Id);
      nrSlHelper->ActivateNrSlBearer (slBearersActivationTime, b.senders, tft);
      tft = Create<LteSlTft> (LteSlTft::Direction::RECEIVE, LteSlTft::CommType::GroupCast, group, dstL2Id);
      nrSlHelper->ActivateNrSlBearer (slBearersActivationTime, b.receivers, tft);
    }

  // co-simulation: applications, the bridge to v2, and the TraCI client
  V2Cosim::Options options;
  options.stepLength = Seconds (stepLength);
  options.camPeriod = camHz > 0.0 ? Seconds (1.0 / camHz) : Seconds (0.0);
  options.camSize = camSize;
  options.maxLatency = MilliSeconds (maxLatencyMs);
  V2Cosim cosim (pool, rsu, groupByKind, port, options);
  cosim.Link ().Connect (bridgePort, connectTimeout);
  std::cout << "v2-cosim: connected to the v2 bridge on port " << bridgePort << std::endl;
  cosim.SendRx (); // "R 1" (nothing sent yet), before SumoSetup brings SUMO to step 1

  Ptr<TraciClient> sumoClient = CreateObject<TraciClient> ();
  sumoClient->SetAttribute ("SumoLaunch", BooleanValue (false));
  sumoClient->SetAttribute ("SumoOrder", UintegerValue (2));
  sumoClient->SetAttribute ("SumoPort", UintegerValue (sumoPort));
  sumoClient->SetAttribute ("SumoWaitForSocket", TimeValue (Seconds (connectTimeout)));
  sumoClient->SetAttribute ("SynchInterval", TimeValue (Seconds (stepLength)));
  sumoClient->SetAttribute ("StartTime", TimeValue (Seconds (0.0)));
  sumoClient->SetAttribute ("PenetrationRate", DoubleValue (1.0));
  sumoClient->SetAttribute ("Altitude", DoubleValue (altitude));

  STARTUP_FCN includeNode = [&cosim] (std::string vehicleId, TraciClient::StationTypeTraCI_t) -> Ptr<Node> {
    return cosim.Include (vehicleId);
  };
  SHUTDOWN_FCN excludeNode = [&cosim] (Ptr<Node> node, std::string vehicleId) { cosim.Exclude (node, vehicleId); };
  sumoClient->SumoSetup (includeNode, excludeNode);

  // SumoSetup brought SUMO to step 1 and made its queries of step 1; the TraciClient steps follow every stepLength
  Simulator::Schedule (MicroSeconds (1), &V2Cosim::ReadTx, &cosim);
  Simulator::Schedule (Seconds (stepLength) - MicroSeconds (1), &V2Cosim::SendRxEveryStep, &cosim);
  Simulator::Stop (Seconds (simTime));
  Simulator::Run ();

  cosim.PrintSummary (std::cout);
  if (!summaryFile.empty ())
    {
      std::ofstream summary (summaryFile, std::ios::app);
      cosim.PrintSummary (summary);
    }
  Simulator::Destroy ();
  return 0;
}
