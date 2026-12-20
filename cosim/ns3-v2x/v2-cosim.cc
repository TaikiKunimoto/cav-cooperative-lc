/* -*-  Mode: C++; c-file-style: "gnu"; indent-tabs-mode:nil; -*- */
/*
 * v2-cosim for 5G-LENA NR V2X v1.1 (CTTC ns-3-dev-v2x-v1.1, ns-3.42): ns-3 (NR-V2X Mode 2 sidelink) side of the
 * closed-loop co-simulation with the v2 controller. Same line protocol and radio parameters as cosim/ns3/v2-cosim.cc
 * (VaN3Twin); this version can also give each message kind its own logical channel or destination, with semi-persistent
 * (SPS) or dynamic (one grant per packet) scheduling and its own reservation interval (see "Bearers" below).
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
 * Every message is broadcast over the sidelink (groupcast). The RSU is one more sidelink UE at a fixed position.
 * By default every message of "T s" is handed to its sender's socket at T + 1 us. With uplinkPhase (v2vPhase) each
 * vehicle sends its uplink (v2v) messages on its own clock instead: when its node is taken from the pool it draws a
 * phase phi ~ U[0, phasePeriod) from its own random stream, and its messages of step s are handed to the socket at
 * T + phi (at least T + 1 us). The RSU's downlink is not shifted. Latencies are measured from that send time, and a
 * reception is reported in the first "R" block after it, so one that arrives after T + step is reported a step later.
 * Optionally every vehicle also sends periodic CAM-sized background packets that are not reported.
 * Free pool nodes are parked far from the road. A reused node's sidelink receivers resynchronise to each sender
 * after a gap without receptions (slRxResyncGapMs; needs cosim/ns3-v2x/lte-rlc-um.patch).
 *
 * Bearers (bearerMode):
 *   shared       all kinds go to 225.0.0.0 / L2 id 255 on one logical channel (as the VaN3Twin version)
 *   perKindLc    same destination, one logical channel per kind (UDP port 8000 + kind); the MAC multiplexes the
 *                kinds of one destination in the same grant when their scheduling types allow it
 *   perKindDest  one destination per kind (225.0.0.k-1 / L2 id 254 + k), so each kind gets its own grants
 * In perKindLc and perKindDest a node gets a transmit bearer only for the kinds it sends (vehicles: uplink, v2v and
 * CAM if camHz > 0; RSU: downlink) and a receive bearer for the destinations it uses.
 *
 * The NR-V2X configuration follows VaN3Twin's v2v-emergencyVehicleAlert-nrv2x.cc example, mapped to the v1.1 API.
 * Requires the TraciClient of VaN3Twin with the attributes SumoLaunch and SumoOrder (cosim/ns3/traci-client.patch),
 * built as a module of this ns-3 tree (cosim/ns3-v2x/setup.sh).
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
#include <array>
#include <bitset>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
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

const char *
KindName (MsgKind kind)
{
  switch (kind)
    {
    case MsgKind::Uplink:
      return "uplink";
    case MsgKind::Downlink:
      return "downlink";
    case MsgKind::V2v:
      return "v2v";
    case MsgKind::Cam:
      return "cam";
    }
  return "?";
}

enum class BearerMode
{
  Shared,
  PerKindLc,
  PerKindDest,
};

BearerMode
ParseBearerMode (const std::string &mode)
{
  if (mode == "shared")
    {
      return BearerMode::Shared;
    }
  if (mode == "perKindLc")
    {
      return BearerMode::PerKindLc;
    }
  if (mode == "perKindDest")
    {
      return BearerMode::PerKindDest;
    }
  NS_FATAL_ERROR ("unknown bearerMode '" << mode << "' (expected shared, perKindLc or perKindDest)");
  return BearerMode::Shared; // not reached
}

// "sps" or "dynamic" -> SidelinkInfo::m_dynamic
bool
ParseDynamic (const std::string &option, const std::string &value)
{
  if (value == "sps")
    {
      return false;
    }
  if (value == "dynamic")
    {
      return true;
    }
  NS_FATAL_ERROR ("unknown value '" << value << "' for " << option << " (expected sps or dynamic)");
  return false; // not reached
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
  using TxCallback = std::function<void (MsgKind, uint32_t)>; // kind and size [byte] of a packet handed to the socket

  static TypeId
  GetTypeId ()
  {
    static TypeId tid =
        TypeId ("ns3::V2CosimApp").SetParent<Application> ().SetGroupName ("V2Cosim").AddConstructor<CosimApp> ();
    return tid;
  }

  // groupByKind[k] and portByKind[k] are the groupcast address and UDP port of MsgKind k (index 0 unused)
  void
  Setup (const std::vector<Ipv4Address> &groupByKind, const std::vector<uint16_t> &portByKind, RxCallback onRx,
         TxCallback onTx = nullptr)
  {
    m_groupByKind = groupByKind;
    m_portByKind = portByKind;
    m_onRx = std::move (onRx);
    m_onTx = std::move (onTx);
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
    if (m_sockets.empty ())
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
    size_t k = static_cast<size_t> (kind);
    m_sockets.front ()->SendTo (packet, 0, InetSocketAddress (m_groupByKind.at (k), m_portByKind.at (k)));
    if (m_onTx)
      {
        m_onTx (kind, static_cast<uint32_t> (payload.size ()));
      }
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
    // one socket per distinct port (the kind is read from the payload, so any socket may deliver any kind)
    std::set<uint16_t> ports (m_portByKind.begin () + 1, m_portByKind.end ());
    for (uint16_t port : ports)
      {
        Ptr<Socket> socket = Socket::CreateSocket (GetNode (), UdpSocketFactory::GetTypeId ());
        socket->Bind (InetSocketAddress (Ipv4Address::GetAny (), port));
        socket->SetRecvCallback (MakeCallback (&CosimApp::HandleRead, this));
        m_sockets.push_back (socket);
      }
  }

  void
  StopApplication () override
  {
    m_camEvent.Cancel ();
    for (auto &socket : m_sockets)
      {
        socket->Close ();
      }
    m_sockets.clear ();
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

  std::vector<Ptr<Socket>> m_sockets;
  std::vector<Ipv4Address> m_groupByKind;
  std::vector<uint16_t> m_portByKind;
  RxCallback m_onRx;
  TxCallback m_onTx; // records only (may be empty)
  std::string m_station;
  Time m_camPeriod;
  uint32_t m_camSize{0};
  EventId m_camEvent;
};

/**
 * Node pool, vehicle <-> node mapping, and the per-step exchange with v2.
 */
/**
 * Communication quality records of a run (written when recordsPrefix is given):
 * - <prefix>_prr.csv: per message kind and 50 m distance bin, the receiver-transmissions and how many of them were
 *   reported to v2 (received within maxLatency). Distance (horizontal) between the sender and the receiver when the
 *   message is handed to the socket. Uplink: the RSU; downlink and v2v: every vehicle on the road (v2v: but the sender)
 * - <prefix>_latency.csv: per message kind and distance bin, the latency histogram of those receptions (1 ms bins)
 * - <prefix>_occupancy.csv: per 100 ms (1000 slots / 2^numerology frames), the sidelink resources (slot x subchannel)
 *   that some transmission used, out of all of them. Counted from the PSCCH trace (SlPscchScheduling), which fires
 *   only for the transmissions that carry SCI 1-A; a transmission without it (e.g. a blind retransmission that the
 *   SCI of the first transmission indicates) is not counted. _kinds.csv counts every PSSCH transmission
 * - <prefix>_kinds.csv: per 100 ms and message kind (uplink, downlink, v2v, cam; unknown = a destination of no kind):
 *   app_msgs / app_bytes   packets the applications handed to their sockets and their size
 *   tx_ndi1 / tx_ndi0      PSSCH transmissions with NDI 1 / 0 (SlPsschScheduling; every transmission of every node)
 *   uses                   resources (slot x subchannel) of those transmissions, overlaps counted
 *   used                   distinct resources that a transmission of this kind used
 *   rsu_used               distinct resources used at the RSU by this kind: the RSU's own transmissions and the
 *                          receptions whose PSCCH the RSU decoded (also corrupted ones). A local occupancy as the RSU
 *                          perceives it (no CBR in 5G-LENA); a lower bound, as it misses undecoded PSCCH
 *   shared_uses            uses on a resource that another transmission (any kind) used in the same slot
 *   sci_rsv / rsv_unused   SCI 1-A with a reservation period > 0 (SPS), and those reservations (the same resource one
 *                          period later) at which the node did not transmit on the same first subchannel
 *   sci_rsv_res / rsv_unused_res
 *                          the resources of those reservations: subchannels x (1 + the retransmissions the SCI
 *                          indicates)
 *   rx_ndi1 / rx_ndi0 (+ _corrupt), rx_sci2_corrupt
 *                          PSSCH transport blocks at receiving nodes (NrSpectrumPhy RxPsschTraceUe, after their
 *                          PSCCH was decoded), how many were corrupted, and how many lost SCI 2 (counted as corrupted)
 *   and per window: vehicles (most vehicles on the road, i.e. pool nodes in use), pssch_used / pssch_uses (all kinds),
 *   rsu_used (all kinds), pscch_decode_fail (PSCCH decode failures, all nodes)
 * A pair whose receiver or sender leaves the road before the message is received is not counted.
 */
class CommRecords
{
public:
  static constexpr double kBinM = 50.0;
  static constexpr size_t kBins = 41; // 0-50 m, ..., 1950-2000 m, 2000 m and more
  static constexpr size_t kKinds = static_cast<size_t> (MsgKind::Cam) + 1; // index = MsgKind (0 and Cam unused)

  static constexpr uint32_t kMaxSubCh = 64; // bitmap width of the per-kind records

  CommRecords (uint32_t maxLatencyMs, uint16_t numerology)
      : m_maxMs (maxLatencyMs),
        m_slotsPerWindow (100u << numerology),
        m_slotsPerSubframe (1u << numerology),
        m_sent (kKinds * kBins, 0),
        m_received (kKinds * kBins, 0),
        m_latency (kKinds * kBins * (maxLatencyMs + 1), 0),
        m_resCount (static_cast<size_t> (100u << numerology) * kMaxSubCh, 0),
        m_resKinds (static_cast<size_t> (100u << numerology) * kMaxSubCh, 0)
  {
  }

  // the destination L2 id of a kind's bearer (bearerMode perKindDest); other ids count as kind "unknown"
  void
  SetKindOfDst (uint32_t dstL2Id, MsgKind kind)
  {
    m_kindOfDst[dstL2Id] = kind;
  }

  // the RSU's IMSI: its own PSSCH transmissions count as resources used at the RSU
  void
  SetRsuImsi (uint64_t imsi)
  {
    m_rsuImsi = imsi;
  }

  // trace NrSpectrumPhy::RxPsschTraceUe of the RSU: a PSSCH whose PSCCH the RSU decoded (also a corrupted one)
  void
  RxPsschAtRsu (SlRxDataPacketTraceParams p)
  {
    if (m_subChSize == 0)
      {
        return; // no PSSCH transmission seen yet (cannot happen: a reception follows a transmission)
      }
    uint32_t s0 = p.m_rbStart / m_subChSize;
    uint32_t s1 = p.m_rbEnd / m_subChSize;
    MarkRsu (Slot (p.m_frameNum, p.m_subframeNum, p.m_slotNum), s0, s1 + 1 - s0, KindIndex (p.m_dstL2Id));
  }

  // the number of vehicles on the road (pool nodes in use) changed to n
  void
  Vehicles (uint32_t n)
  {
    WindowRow &row = Row (static_cast<uint64_t> (Simulator::Now ().GetMilliSeconds () / 100));
    row.vehMax = row.vehChanged ? std::max (row.vehMax, n) : n;
    row.vehEnd = n;
    row.vehChanged = true;
  }

  // an application handed a packet of this kind (v2's message or a background CAM) to its socket
  void
  AppTx (MsgKind kind, uint32_t bytes)
  {
    uint64_t window = static_cast<uint64_t> (Simulator::Now ().GetMilliSeconds () / 100);
    KindCounts &c = Row (window).kind[static_cast<size_t> (kind)];
    ++c.appMsgs;
    c.appBytes += bytes;
  }

  // trace NrSlUeMac::SlPsschScheduling: every PSSCH transmission of a node (also those without SCI 1-A)
  void
  PsschScheduled (SlPsschUeMacStatParameters p)
  {
    uint64_t slot = Slot (p.frameNum, p.subframeNum, p.slotNum);
    Advance (slot);
    NS_ABORT_MSG_IF (p.subChannelSize == 0, "PSSCH trace without a subchannel size");
    uint32_t s0 = p.rbStart / p.subChannelSize;
    uint32_t len = p.rbLength / p.subChannelSize;
    NS_ABORT_MSG_IF (s0 + len > kMaxSubCh,
                     "PSSCH on subchannels up to " << s0 + len << " (records hold " << kMaxSubCh << ")");
    size_t k = KindIndex (p.dstL2Id);
    KindCounts &c = Row (slot / m_slotsPerWindow).kind[k];
    if (p.ndi)
      {
        ++c.txNdi1;
      }
    else
      {
        ++c.txNdi0;
      }
    c.uses += len;
    uint32_t base = static_cast<uint32_t> (slot % m_slotsPerWindow) * kMaxSubCh;
    for (uint32_t s = s0; s < s0 + len; ++s)
      {
        if (m_resCount[base + s] < 255)
          {
            ++m_resCount[base + s];
          }
        m_resKinds[base + s] |= static_cast<uint8_t> (1u << k);
      }
    m_psschTx.push_back ({static_cast<uint8_t> (k), base, static_cast<uint8_t> (s0), static_cast<uint8_t> (len)});
    m_psschAny = true;
    // a reservation that this node announced one period earlier for this resource is used
    auto range = m_reservations.equal_range (slot);
    for (auto it = range.first; it != range.second; ++it)
      {
        if (it->second.imsi == p.imsi && it->second.subChStart == s0)
          {
            m_reservations.erase (it);
            break;
          }
      }
    m_lastPssch[p.imsi] = {slot, s0, static_cast<uint8_t> (k)};
    m_subChSize = p.subChannelSize;
    if (p.imsi == m_rsuImsi)
      {
        MarkRsu (slot, s0, len, k);
      }
  }

  // trace NrSlUeMac::SlPscchScheduling (fires after SlPsschScheduling of the same transmission): the SPS reservation
  // that the SCI 1-A announces, i.e. the same resource one reservation period later
  void
  PscchReserved (SlPscchUeMacStatParameters p)
  {
    uint64_t slot = Slot (p.frameNum, p.subframeNum, p.slotNum);
    Advance (slot);
    if (p.slResourceReservePeriod == 0)
      {
        return; // dynamic grant: nothing reserved
      }
    size_t k = 0;
    auto last = m_lastPssch.find (p.imsi);
    if (last != m_lastPssch.end () && last->second.slot == slot && last->second.subChStart == p.slPsschSubChStart)
      {
        k = last->second.kind;
      }
    // the SCI reserves its transmission and the retransmissions it indicates (gap 255: none), one period later
    uint32_t slots = 1 + (p.gapReTx1 != std::numeric_limits<uint8_t>::max () ? 1 : 0) +
                     (p.gapReTx2 != std::numeric_limits<uint8_t>::max () ? 1 : 0);
    uint32_t res = slots * p.slPsschSubChLength;
    KindCounts &c = Row (slot / m_slotsPerWindow).kind[k];
    ++c.sciRsv;
    c.sciRsvRes += res;
    m_reservations.emplace (slot + static_cast<uint64_t> (p.slResourceReservePeriod) * m_slotsPerSubframe,
                            Reservation{p.imsi, p.slPsschSubChStart, static_cast<uint8_t> (k), res});
  }

  // trace NrSpectrumPhy::RxPsschTraceUe: a PSSCH transport block at a receiving node whose PSCCH was decoded
  void
  RxPssch (SlRxDataPacketTraceParams p)
  {
    uint64_t slot = Slot (p.m_frameNum, p.m_subframeNum, p.m_slotNum);
    KindCounts &c = Row (slot / m_slotsPerWindow).kind[KindIndex (p.m_dstL2Id)];
    if (p.m_ndi)
      {
        ++c.rxNdi1;
        c.rxNdi1Corrupt += p.m_corrupt ? 1 : 0;
      }
    else
      {
        ++c.rxNdi0;
        c.rxNdi0Corrupt += p.m_corrupt ? 1 : 0;
      }
    c.rxSci2Corrupt += p.m_sci2Corrupted ? 1 : 0;
  }

  // trace NrSpectrumPhy::SlPscchDecodeFailure (a counter)
  void
  PscchDecodeFailure (uint64_t oldValue, uint64_t newValue)
  {
    Row (static_cast<uint64_t> (Simulator::Now ().GetMilliSeconds () / 100)).pscchDecodeFail += newValue - oldValue;
  }

  static uint8_t
  Bin (const Vector &a, const Vector &b)
  {
    double d = std::hypot (a.x - b.x, a.y - b.y);
    return static_cast<uint8_t> (std::min<double> (kBins - 1, std::floor (d / kBinM)));
  }

  void
  Sent (MsgKind kind, uint8_t bin)
  {
    ++m_sent[Index (kind, bin)];
  }

  void
  Unsent (MsgKind kind, uint8_t bin)
  {
    --m_sent[Index (kind, bin)];
  }

  void
  Received (MsgKind kind, uint8_t bin, int64_t latencyUs)
  {
    ++m_received[Index (kind, bin)];
    uint64_t ms = std::min<uint64_t> (m_maxMs, static_cast<uint64_t> (std::max<int64_t> (0, latencyUs)) / 1000);
    ++m_latency[Index (kind, bin) * (m_maxMs + 1) + ms];
  }

  // trace NrSlUeMac::SlPscchScheduling: one PSCCH/PSSCH transmission of a node
  void
  Scheduled (SlPscchUeMacStatParameters p)
  {
    if (m_totalSubCh == 0)
      {
        m_totalSubCh = p.totalSubChannels;
        m_used.assign (static_cast<size_t> (m_slotsPerWindow) * m_totalSubCh, false);
      }
    uint64_t slot = (static_cast<uint64_t> (p.frameNum) * 10 + p.subframeNum) * m_slotsPerSubframe + p.slotNum;
    uint64_t window = slot / m_slotsPerWindow;
    while (m_window < window)
      {
        CloseWindow ();
      }
    size_t base = static_cast<size_t> (slot % m_slotsPerWindow) * m_totalSubCh;
    uint32_t end = std::min<uint32_t> (m_totalSubCh, p.slPsschSubChStart + p.slPsschSubChLength);
    for (uint32_t s = p.slPsschSubChStart; s < end; ++s)
      {
        ++m_uses;
        if (!m_used[base + s])
          {
            m_used[base + s] = true;
            ++m_usedCount;
          }
      }
  }

  void
  Write (const std::string &prefix)
  {
    if (m_totalSubCh > 0)
      {
        CloseWindow (); // the window of the last transmission
      }
    std::ofstream prr (prefix + "_prr.csv");
    prr << "kind,dist_from_m,dist_to_m,sent,received\n";
    std::ofstream latency (prefix + "_latency.csv");
    latency << "kind,dist_from_m,latency_ms,count\n";
    for (MsgKind kind : {MsgKind::Uplink, MsgKind::Downlink, MsgKind::V2v})
      {
        for (size_t bin = 0; bin < kBins; ++bin)
          {
            size_t i = Index (kind, static_cast<uint8_t> (bin));
            if (m_sent[i] == 0 && m_received[i] == 0)
              {
                continue;
              }
            prr << KindName (kind) << "," << bin * kBinM << ",";
            if (bin + 1 < kBins)
              {
                prr << (bin + 1) * kBinM;
              }
            prr << "," << m_sent[i] << "," << m_received[i] << "\n";
            for (uint32_t ms = 0; ms <= m_maxMs; ++ms)
              {
                uint64_t count = m_latency[i * (m_maxMs + 1) + ms];
                if (count > 0)
                  {
                    latency << KindName (kind) << "," << bin * kBinM << "," << ms << "," << count << "\n";
                  }
              }
          }
      }
    std::ofstream occupancy (prefix + "_occupancy.csv");
    occupancy << "window_start_s,used,uses,resources\n";
    uint64_t resources = static_cast<uint64_t> (m_slotsPerWindow) * m_totalSubCh;
    for (size_t w = 0; w < m_windows.size (); ++w)
      {
        occupancy << w / 10 << "." << w % 10 << "," << m_windows[w].first << "," << m_windows[w].second << ","
                  << resources << "\n";
      }
    WriteKinds (prefix, resources);
  }

  // latency percentiles [ms] per kind (all distances) and the mean / max occupancy, for the run summary
  void
  PrintSummary (std::ostream &os) const
  {
    for (MsgKind kind : {MsgKind::Uplink, MsgKind::Downlink, MsgKind::V2v})
      {
        std::vector<uint64_t> hist (m_maxMs + 1, 0);
        uint64_t total = 0;
        for (size_t bin = 0; bin < kBins; ++bin)
          {
            size_t i = Index (kind, static_cast<uint8_t> (bin));
            for (uint32_t ms = 0; ms <= m_maxMs; ++ms)
              {
                hist[ms] += m_latency[i * (m_maxMs + 1) + ms];
                total += m_latency[i * (m_maxMs + 1) + ms];
              }
          }
        os << " latency_ms_" << KindName (kind) << "_p50/p90/p99=" << Percentile (hist, total, 0.50) << "/"
           << Percentile (hist, total, 0.90) << "/" << Percentile (hist, total, 0.99);
      }
    double sum = 0.0;
    double max = 0.0;
    uint64_t resources = static_cast<uint64_t> (m_slotsPerWindow) * m_totalSubCh;
    for (const auto &w : m_windows)
      {
        double share = resources > 0 ? static_cast<double> (w.first) / resources : 0.0;
        sum += share;
        max = std::max (max, share);
      }
    os << " occupancy_mean=" << (m_windows.empty () ? 0.0 : sum / m_windows.size ()) << " occupancy_max=" << max;
    // the same from every PSSCH transmission (_kinds.csv), and the uses counted by both traces
    double psschSum = 0.0;
    double psschMax = 0.0;
    uint64_t pscchUses = 0;
    uint64_t psschUses = 0;
    for (const auto &w : m_windows)
      {
        pscchUses += w.second;
      }
    for (uint64_t w = 0; w < m_psschWindow && w < m_rows.size (); ++w)
      {
        double share = resources > 0 ? static_cast<double> (m_rows[w].psschUsed) / resources : 0.0;
        psschSum += share;
        psschMax = std::max (psschMax, share);
      }
    for (const auto &row : m_rows)
      {
        for (const auto &c : row.kind)
          {
            psschUses += c.uses;
          }
      }
    os << " pssch_occupancy_mean=" << (m_psschWindow == 0 ? 0.0 : psschSum / m_psschWindow)
       << " pssch_occupancy_max=" << psschMax << " pscch_uses=" << pscchUses << " pssch_uses=" << psschUses
       << " reservations_after_end=" << m_rsvAfterEnd << " rsu_late=" << m_rsuLate;
  }

private:
  struct KindCounts
  {
    uint64_t appMsgs{0};
    uint64_t appBytes{0};
    uint64_t txNdi1{0};
    uint64_t txNdi0{0};
    uint64_t uses{0};
    uint64_t used{0};
    uint64_t rsuUsed{0};
    uint64_t sharedUses{0};
    uint64_t sciRsv{0};
    uint64_t rsvUnused{0};
    uint64_t sciRsvRes{0};
    uint64_t rsvUnusedRes{0};
    uint64_t rxNdi1{0};
    uint64_t rxNdi1Corrupt{0};
    uint64_t rxNdi0{0};
    uint64_t rxNdi0Corrupt{0};
    uint64_t rxSci2Corrupt{0};
  };

  struct WindowRow
  {
    std::array<KindCounts, kKinds> kind{}; // index = MsgKind; 0 = unknown destination
    uint64_t psschUsed{0};
    uint64_t rsuUsed{0};
    uint64_t pscchDecodeFail{0};
    uint32_t vehMax{0};      // most vehicles on the road (nodes in use) after a change in this window
    uint32_t vehEnd{0};      // vehicles after the last change in this window
    bool vehChanged{false};  // a vehicle entered or left in this window
  };

  struct Reservation
  {
    uint64_t imsi;
    uint32_t subChStart;
    uint8_t kind;
    uint32_t res; // resources (slot x subchannel) the SCI reserved one period later
  };

  struct LastPssch
  {
    uint64_t slot;
    uint32_t subChStart;
    uint8_t kind;
  };

  struct PsschTx
  {
    uint8_t kind;
    uint32_t base;
    uint8_t s0;
    uint8_t len;
  };

  static size_t
  Index (MsgKind kind, uint8_t bin)
  {
    return static_cast<size_t> (kind) * kBins + bin;
  }

  uint64_t
  Slot (uint32_t frame, uint32_t subframe, uint32_t slot) const
  {
    return (static_cast<uint64_t> (frame) * 10 + subframe) * m_slotsPerSubframe + slot;
  }

  size_t
  KindIndex (uint32_t dstL2Id) const
  {
    auto it = m_kindOfDst.find (dstL2Id);
    return it == m_kindOfDst.end () ? 0 : static_cast<size_t> (it->second);
  }

  WindowRow &
  Row (uint64_t window)
  {
    if (window >= m_rows.size ())
      {
        m_rows.resize (window + 1);
      }
    return m_rows[window];
  }

  // before a transmission at this slot: reservations due earlier were not used, and finished windows are closed
  void
  Advance (uint64_t slot)
  {
    m_lastSlot = std::max (m_lastSlot, slot);
    while (!m_reservations.empty () && m_reservations.begin ()->first < slot)
      {
        auto it = m_reservations.begin ();
        KindCounts &c = Row (it->first / m_slotsPerWindow).kind[it->second.kind];
        ++c.rsvUnused;
        c.rsvUnusedRes += it->second.res;
        m_reservations.erase (it);
      }
    uint64_t window = slot / m_slotsPerWindow;
    while (m_psschWindow < window)
      {
        ClosePsschWindow ();
      }
  }

  void
  ClosePsschWindow ()
  {
    WindowRow &row = Row (m_psschWindow);
    for (size_t i = 0; i < m_resCount.size (); ++i)
      {
        if (m_resCount[i] == 0)
          {
            continue;
          }
        ++row.psschUsed;
        for (size_t k = 0; k < kKinds; ++k)
          {
            if (m_resKinds[i] & (1u << k))
              {
                ++row.kind[k].used;
              }
          }
      }
    for (const auto &tx : m_psschTx)
      {
        for (uint32_t s = tx.s0; s < static_cast<uint32_t> (tx.s0) + tx.len; ++s)
          {
            if (m_resCount[tx.base + s] > 1)
              {
                ++row.kind[tx.kind].sharedUses;
              }
          }
      }
    std::fill (m_resCount.begin (), m_resCount.end (), 0);
    std::fill (m_resKinds.begin (), m_resKinds.end (), 0);
    m_psschTx.clear ();
    ++m_psschWindow;
  }

  // a resource used at the RSU (its own transmission, or a reception whose PSCCH it decoded). Transmissions are traced
  // a few slots ahead and receptions at the end of the slot, so a window is closed one window later
  void
  MarkRsu (uint64_t slot, uint32_t s0, uint32_t len, size_t kind)
  {
    uint64_t window = slot / m_slotsPerWindow;
    if (window < m_rsuClosed)
      {
        ++m_rsuLate; // its window is already closed (not expected)
        return;
      }
    auto &map = m_rsuMaps[window];
    if (map.empty ())
      {
        map.assign (static_cast<size_t> (m_slotsPerWindow) * kMaxSubCh, 0);
      }
    uint32_t base = static_cast<uint32_t> (slot % m_slotsPerWindow) * kMaxSubCh;
    for (uint32_t s = s0; s < std::min<uint32_t> (s0 + len, kMaxSubCh); ++s)
      {
        map[base + s] |= static_cast<uint8_t> (1u << kind);
      }
    CloseRsuWindows (window > 0 ? window - 1 : 0);
  }

  // close the RSU windows before this one
  void
  CloseRsuWindows (uint64_t before)
  {
    while (!m_rsuMaps.empty () && m_rsuMaps.begin ()->first < before)
      {
        auto it = m_rsuMaps.begin ();
        WindowRow &row = Row (it->first);
        for (uint8_t bits : it->second)
          {
            if (bits == 0)
              {
                continue;
              }
            ++row.rsuUsed;
            for (size_t k = 0; k < kKinds; ++k)
              {
                if (bits & (1u << k))
                  {
                    ++row.kind[k].rsuUsed;
                  }
              }
          }
        m_rsuMaps.erase (it);
      }
    m_rsuClosed = std::max (m_rsuClosed, before);
  }

  void
  WriteKinds (const std::string &prefix, uint64_t resources)
  {
    CloseRsuWindows (std::numeric_limits<uint64_t>::max ());
    if (m_psschAny)
      {
        ClosePsschWindow (); // the window of the last transmission
      }
    for (const auto &[slot, r] : m_reservations)
      {
        if (slot <= m_lastSlot)
          {
            KindCounts &c = Row (slot / m_slotsPerWindow).kind[r.kind];
            ++c.rsvUnused;
            c.rsvUnusedRes += r.res;
          }
        else
          {
            ++m_rsvAfterEnd; // due after the last transmission of the run
          }
      }
    m_reservations.clear ();
    const std::array<std::pair<size_t, const char *>, kKinds> kinds = {
        {{static_cast<size_t> (MsgKind::Uplink), "uplink"},
         {static_cast<size_t> (MsgKind::Downlink), "downlink"},
         {static_cast<size_t> (MsgKind::V2v), "v2v"},
         {static_cast<size_t> (MsgKind::Cam), "cam"},
         {0, "unknown"}}};
    std::ofstream out (prefix + "_kinds.csv");
    out << "window_start_s,resources,vehicles,pssch_used,pssch_uses,rsu_used,pscch_decode_fail";
    for (const auto &[k, name] : kinds)
      {
        for (const char *col : {"app_msgs", "app_bytes", "tx_ndi1", "tx_ndi0", "uses", "used", "rsu_used",
                                "shared_uses", "sci_rsv", "rsv_unused", "sci_rsv_res", "rsv_unused_res", "rx_ndi1",
                                "rx_ndi1_corrupt", "rx_ndi0", "rx_ndi0_corrupt", "rx_sci2_corrupt"})
          {
            out << "," << name << "_" << col;
          }
      }
    out << "\n";
    uint32_t vehicles = 0; // on the road at the start of the window
    for (size_t w = 0; w < m_rows.size (); ++w)
      {
        const WindowRow &row = m_rows[w];
        uint32_t vehMax = row.vehChanged ? std::max (vehicles, row.vehMax) : vehicles;
        vehicles = row.vehChanged ? row.vehEnd : vehicles;
        uint64_t uses = 0;
        for (const auto &c : row.kind)
          {
            uses += c.uses;
          }
        out << w / 10 << "." << w % 10 << "," << resources << "," << vehMax << "," << row.psschUsed << "," << uses
            << "," << row.rsuUsed << "," << row.pscchDecodeFail;
        for (const auto &[k, name] : kinds)
          {
            const KindCounts &c = row.kind[k];
            out << "," << c.appMsgs << "," << c.appBytes << "," << c.txNdi1 << "," << c.txNdi0 << "," << c.uses << ","
                << c.used << "," << c.rsuUsed << "," << c.sharedUses << "," << c.sciRsv << "," << c.rsvUnused << ","
                << c.sciRsvRes << "," << c.rsvUnusedRes << "," << c.rxNdi1 << "," << c.rxNdi1Corrupt << ","
                << c.rxNdi0 << "," << c.rxNdi0Corrupt << "," << c.rxSci2Corrupt;
          }
        out << "\n";
      }
  }

  static std::string
  Percentile (const std::vector<uint64_t> &hist, uint64_t total, double q)
  {
    if (total == 0)
      {
        return "-";
      }
    uint64_t rank = static_cast<uint64_t> (std::ceil (q * total));
    uint64_t seen = 0;
    for (size_t ms = 0; ms < hist.size (); ++ms)
      {
        seen += hist[ms];
        if (seen >= rank)
          {
            return std::to_string (ms);
          }
      }
    return std::to_string (hist.size () - 1);
  }

  void
  CloseWindow ()
  {
    m_windows.emplace_back (m_usedCount, m_uses);
    std::fill (m_used.begin (), m_used.end (), false);
    m_usedCount = 0;
    m_uses = 0;
    ++m_window;
  }

  uint32_t m_maxMs;
  uint32_t m_slotsPerWindow;
  uint32_t m_slotsPerSubframe;
  std::vector<uint64_t> m_sent;     // [kind][bin]
  std::vector<uint64_t> m_received; // [kind][bin]
  std::vector<uint64_t> m_latency;  // [kind][bin][ms]
  uint32_t m_totalSubCh{0};
  std::vector<bool> m_used; // [slot in the window][subchannel]
  uint64_t m_window{0};
  uint32_t m_usedCount{0};
  uint32_t m_uses{0};
  std::vector<std::pair<uint32_t, uint32_t>> m_windows; // (used resources, uses) per window
  // per-kind records (_kinds.csv)
  std::map<uint32_t, MsgKind> m_kindOfDst;
  std::vector<WindowRow> m_rows;      // [window]
  std::vector<uint8_t> m_resCount;    // [slot in the PSSCH window][subchannel]: transmissions (saturating)
  std::vector<uint8_t> m_resKinds;    // same: bit k = a transmission of kind k
  std::vector<PsschTx> m_psschTx;     // the transmissions of the PSSCH window
  uint64_t m_psschWindow{0};
  bool m_psschAny{false};
  std::multimap<uint64_t, Reservation> m_reservations; // due slot -> announced reservation
  std::unordered_map<uint64_t, LastPssch> m_lastPssch; // imsi -> its last PSSCH transmission
  uint64_t m_lastSlot{0};
  uint64_t m_rsvAfterEnd{0};
  uint32_t m_subChSize{0};                                    // from the PSSCH trace
  uint64_t m_rsuImsi{std::numeric_limits<uint64_t>::max ()}; // none
  std::map<uint64_t, std::vector<uint8_t>> m_rsuMaps;         // window -> [slot][subchannel]: bit k = kind k at the RSU
  uint64_t m_rsuClosed{0};                                    // RSU windows before this are closed
  uint64_t m_rsuLate{0};                                      // RSU resources whose window was already closed
};

class V2Cosim
{
public:
  struct Options
  {
    Time stepLength;
    Time camPeriod; // zero: no background CAMs
    uint32_t camSize;
    Time maxLatency; // receptions later than this are not reported
    bool uplinkPhase{false}; // send each vehicle's uplink messages at its own phase within the step
    bool v2vPhase{false};    // same for its v2v messages
    Time phasePeriod;        // phases are drawn from U[0, phasePeriod)
    int64_t phaseStream{0};  // random stream of the phases (used only when a phase is on)
  };

  V2Cosim (const NodeContainer &pool, Ptr<Node> rsu, const std::vector<Ipv4Address> &groupByKind,
           const std::vector<uint16_t> &portByKind, const Options &options, CommRecords *records)
      : m_options (options),
        m_records (records)
  {
    auto onRx = [this] (uint32_t msgId, MsgKind kind, const std::string &receiver) { OnRx (msgId, kind, receiver); };
    CosimApp::TxCallback onTx = nullptr;
    if (m_records != nullptr)
      {
        onTx = [this] (MsgKind kind, uint32_t bytes) { m_records->AppTx (kind, bytes); };
      }
    for (uint32_t i = 0; i < pool.GetN (); ++i)
      {
        Ptr<CosimApp> app = CreateObject<CosimApp> ();
        app->Setup (groupByKind, portByKind, onRx, onTx);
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
    m_rsuApp->Setup (groupByKind, portByKind, onRx, onTx);
    m_rsuApp->SetStation (kRsuId);
    rsu->AddApplication (m_rsuApp);
    m_rsuApp->SetStartTime (Seconds (0.0));
    m_rng = CreateObject<UniformRandomVariable> ();
    if (m_options.uplinkPhase || m_options.v2vPhase)
      {
        // an explicit stream: the automatically numbered streams of the other random variables stay as without phases
        m_phaseRng = CreateObjectWithAttributes<UniformRandomVariable> ("Stream", IntegerValue (m_options.phaseStream));
      }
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
    if (m_phaseRng)
      {
        m_phase[vehicleId] =
            NanoSeconds (static_cast<int64_t> (m_phaseRng->GetValue (0.0, m_options.phasePeriod.GetNanoSeconds ())));
      }
    m_maxInUse = std::max<uint32_t> (m_maxInUse, static_cast<uint32_t> (m_apps.size () - m_free.size ()));
    if (m_records != nullptr)
      {
        m_records->Vehicles (static_cast<uint32_t> (m_apps.size () - m_free.size ()));
      }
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
    m_phase.erase (vehicleId);
    ForgetPairsOf (vehicleId);
    if (m_records != nullptr)
      {
        m_records->Vehicles (static_cast<uint32_t> (m_apps.size () - m_free.size ()));
      }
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
        m_sentByKind[kind] += 1;
        Time delay = SendDelay (sender, kind);
        m_sent[msgId] = Simulator::Now () + delay;
        if (delay.IsZero ())
          {
            RecordTx (app, sender, msgId, kind);
            app->Transmit (msgId, kind, size);
          }
        else
          {
            ++m_phaseDelayed;
            Simulator::Schedule (delay, &V2Cosim::TransmitLater, this, app, sender, msgId, kind, size);
          }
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
       << " unknown_sender=" << m_unknownSender << " max_nodes_in_use=" << m_maxInUse << "/" << m_apps.size ();
    if (m_phaseRng)
      {
        os << " phase_delayed=" << m_phaseDelayed << " phase_dropped=" << m_phaseDropped;
      }
    if (m_records != nullptr)
      {
        m_records->PrintSummary (os);
      }
    os << " finished=" << (m_finishReason.empty () ? "no" : m_finishReason) << std::endl;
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

  // ReadTx runs at T + 1 us; a phased message of step s goes to the socket at T + phi (not before T + 1 us)
  Time
  SendDelay (const std::string &sender, MsgKind kind) const
  {
    bool phased = (kind == MsgKind::Uplink && m_options.uplinkPhase) || (kind == MsgKind::V2v && m_options.v2vPhase);
    if (!phased || sender == kRsuId)
      {
        return Time (0);
      }
    auto it = m_phase.find (sender);
    NS_ABORT_MSG_IF (it == m_phase.end (), "no phase for vehicle " << sender);
    return std::max (Time (0), it->second - MicroSeconds (1));
  }

  void
  TransmitLater (Ptr<CosimApp> app, std::string sender, uint32_t msgId, MsgKind kind, uint32_t size)
  {
    if (app->GetStation () != sender)
      {
        ++m_phaseDropped; // the vehicle left before its send time (only possible with phasePeriod > stepLength)
        m_sent.erase (msgId);
        return;
      }
    RecordTx (app, sender, msgId, kind);
    app->Transmit (msgId, kind, size);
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
    auto tx = m_tx.find (msgId);
    if (tx != m_tx.end ())
      {
        auto pair = tx->second.pending.find (receiver);
        if (pair != tx->second.pending.end ())
          {
            m_records->Received (kind, pair->second, latency.GetMicroSeconds ());
            tx->second.pending.erase (pair);
          }
      }
  }

  // records: the receivers of a message and their distance bins, when the message is handed to the socket
  void
  RecordTx (Ptr<CosimApp> app, const std::string &sender, uint32_t msgId, MsgKind kind)
  {
    if (m_records == nullptr || kind == MsgKind::Cam)
      {
        return;
      }
    Vector from = app->GetNode ()->GetObject<MobilityModel> ()->GetPosition ();
    TxRecord &tx = m_tx[msgId];
    tx.kind = kind;
    tx.sender = sender;
    auto add = [&] (const std::string &receiver, Ptr<CosimApp> to) {
      uint8_t bin = CommRecords::Bin (from, to->GetNode ()->GetObject<MobilityModel> ()->GetPosition ());
      tx.pending[receiver] = bin;
      m_records->Sent (kind, bin);
    };
    if (kind == MsgKind::Uplink)
      {
        add (kRsuId, m_rsuApp);
        return;
      }
    for (const auto &[vehicle, index] : m_index)
      {
        if (vehicle != sender)
          {
            add (vehicle, m_apps[index]);
          }
      }
  }

  // records: a vehicle left the road; its pairs whose reception is still open are not counted
  void
  ForgetPairsOf (const std::string &vehicleId)
  {
    for (auto it = m_tx.begin (); it != m_tx.end ();)
      {
        TxRecord &tx = it->second;
        if (tx.sender == vehicleId)
          {
            for (const auto &[receiver, bin] : tx.pending)
              {
                m_records->Unsent (tx.kind, bin);
              }
            it = m_tx.erase (it);
            continue;
          }
        auto pair = tx.pending.find (vehicleId);
        if (pair != tx.pending.end ())
          {
            m_records->Unsent (tx.kind, pair->second);
            tx.pending.erase (pair);
          }
        ++it;
      }
  }

  void
  ForgetOldTransmissions ()
  {
    Time now = Simulator::Now ();
    for (auto it = m_sent.begin (); it != m_sent.end ();)
      {
        if (now - it->second > m_options.maxLatency)
          {
            m_tx.erase (it->first); // its open pairs stay counted as not received
            it = m_sent.erase (it);
          }
        else
          {
            ++it;
          }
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

  struct TxRecord
  {
    MsgKind kind{MsgKind::Cam};
    std::string sender;
    std::unordered_map<std::string, uint8_t> pending; // receiver -> distance bin, until it is received
  };

  Options m_options;
  CommRecords *m_records; // null: no records
  std::unordered_map<uint32_t, TxRecord> m_tx; // records: messages within maxLatency
  BridgeLink m_link;
  std::vector<Ptr<CosimApp>> m_apps;
  Ptr<CosimApp> m_rsuApp;
  std::vector<uint32_t> m_free;
  std::map<std::string, uint32_t> m_index;
  Ptr<UniformRandomVariable> m_rng;
  Ptr<UniformRandomVariable> m_phaseRng; // null unless uplinkPhase or v2vPhase
  std::map<std::string, Time> m_phase;    // vehicle -> send phase within the step
  std::unordered_map<uint32_t, Time> m_sent;
  std::map<MsgKind, uint64_t> m_sentByKind;
  std::vector<std::string> m_rxLines;
  uint64_t m_rxStep{0};
  uint64_t m_txStep{0};
  uint64_t m_rxReported{0};
  uint64_t m_rxLate{0};
  uint64_t m_unknownSender{0};
  uint64_t m_phaseDelayed{0};
  uint64_t m_phaseDropped{0};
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
  double rsuAltitude = 5.0; // negative: same as altitude
  std::string bearerMode = "perKindDest"; // VaN3Twin version: shared
  // scheduling per message kind: "sps" (semi-persistent, reservation every rri*Ms) or "dynamic" (one grant per packet)
  std::string schedUplink = "sps";
  std::string schedDownlink = "sps";
  std::string schedV2v = "sps";
  std::string schedCam = "sps";
  uint16_t rriUplinkMs = 0; // 0: ReservationPeriod
  uint16_t rriDownlinkMs = 0;
  uint16_t rriV2vMs = 0;
  uint16_t rriCamMs = 0;
  double maxLossDb = 150.0; // receivers beyond this path loss are skipped (parked pool nodes are far beyond it)
  std::string summaryFile;
  std::string recordsPrefix; // empty: no communication quality records
  bool uplinkPhase = true; // each vehicle sends its uplink messages at its own phase within the step
  bool v2vPhase = true;    // same for its v2v messages
  double phasePeriodMs = 0.0; // phases ~ U[0, phasePeriodMs) (0: stepLength)
  int64_t phaseStream = 1000000; // random stream of the phases (above the streams assigned to the NR devices)

  // NR-V2X sidelink. The defaults are the base setting of the evaluation (TSK-159); where they differ, the value of
  // VaN3Twin's v2v-emergencyVehicleAlert-nrv2x example is given in the comment
  Time slBearersActivationTime = Seconds (0.0);
  double centralFrequencyBandSl = 5.915e9; // example: 5.89e9
  uint16_t bandwidthBandSl = 200;          // [100 kHz] 20 MHz (example: 400)
  double txPower = 23;
  std::string tddPattern = "UL|UL|UL|UL|UL|UL|UL|UL|UL|UL|";
  std::string slBitMap = "1|1|1|1|1|1|1|1|1|1";
  uint16_t numerologyBwpSl = 1; // example: 2
  uint16_t slSensingWindow = 100;
  uint16_t slSelectionWindow = 5;
  uint16_t slSubchannelSize = 10;
  uint16_t slMaxNumPerReserve = 3;
  double slProbResourceKeep = 0.0;
  uint16_t slMaxTxTransNumPssch = 2; // example: 5
  uint16_t reservationPeriod = 100; // default resource reservation interval of the SPS logical channels [ms] (example: 20)
  bool enableBlindReTx = true;     // blind retransmissions (HARQ without PSFCH feedback), up to slMaxTxTransNumPssch
  bool enableSensing = true; // example: false
  uint16_t t1 = 2;
  uint16_t t2 = 81;
  int slThresPsschRsrp = -128;
  bool enableChannelRandomness = true; // shadowing and channel updates (example: false)
  uint16_t channelUpdatePeriod = 500;
  uint8_t mcs = 14;
  // the grant's TB carries what the buffers hold at each transmission, up to the whole TB (as a 3GPP MAC fills the
  // grant); false: every SPS transmission keeps the per-LC sizes of the selection (5G-LENA as released), so a grown
  // buffer waits for the next reservation
  bool allocateWholeTb = true;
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
  cmd.AddValue ("bearerMode",
                "shared: all kinds on one logical channel and destination; perKindLc: one logical channel per kind, "
                "same destination; perKindDest: one destination (and logical channel) per kind",
                bearerMode);
  cmd.AddValue ("schedUplink", "Scheduling of uplink messages: sps or dynamic", schedUplink);
  cmd.AddValue ("schedDownlink", "Scheduling of downlink messages: sps or dynamic", schedDownlink);
  cmd.AddValue ("schedV2v", "Scheduling of v2v messages: sps or dynamic", schedV2v);
  cmd.AddValue ("schedCam", "Scheduling of background CAM packets: sps or dynamic", schedCam);
  cmd.AddValue ("rriUplinkMs", "SPS reservation interval of uplink messages [ms] (0: ReservationPeriod)", rriUplinkMs);
  cmd.AddValue ("rriDownlinkMs", "SPS reservation interval of downlink messages [ms] (0: ReservationPeriod)",
                rriDownlinkMs);
  cmd.AddValue ("rriV2vMs", "SPS reservation interval of v2v messages [ms] (0: ReservationPeriod)", rriV2vMs);
  cmd.AddValue ("rriCamMs", "SPS reservation interval of background CAM packets [ms] (0: ReservationPeriod)", rriCamMs);
  cmd.AddValue ("maxLossDb", "The spectrum channel skips receivers with a larger path loss [dB]", maxLossDb);
  cmd.AddValue ("summaryFile", "Append the run summary to this file", summaryFile);
  cmd.AddValue ("recordsPrefix",
                "Write the communication quality records to <prefix>_prr.csv, _latency.csv and _occupancy.csv "
                "(empty: none)",
                recordsPrefix);
  cmd.AddValue ("uplinkPhase", "Each vehicle sends its uplink messages at its own phase within the step", uplinkPhase);
  cmd.AddValue ("v2vPhase", "Each vehicle sends its v2v messages at its own phase within the step", v2vPhase);
  cmd.AddValue ("phasePeriodMs", "Send phases are drawn from U[0, phasePeriodMs) [ms] (0: stepLength)", phasePeriodMs);
  cmd.AddValue ("phaseStream", "Random stream of the send phases", phaseStream);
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
  cmd.AddValue ("ReservationPeriod", "Default SPS resource reservation interval [ms]", reservationPeriod);
  cmd.AddValue ("enableBlindReTx", "Blind retransmissions (HARQ without feedback) up to slMaxTxTransNumPssch",
                enableBlindReTx);
  cmd.AddValue ("enableSensing", "Sensing-based resource selection", enableSensing);
  cmd.AddValue ("t1", "Start of the selection window [slots]", t1);
  cmd.AddValue ("t2", "End of the selection window [slots]", t2);
  cmd.AddValue ("slThresPsschRsrp", "RSRP threshold for sensing [dBm]", slThresPsschRsrp);
  cmd.AddValue ("enableChannelRandomness", "Enable shadowing and channel updates", enableChannelRandomness);
  cmd.AddValue ("channelUpdatePeriod", "Channel update period [ms]", channelUpdatePeriod);
  cmd.AddValue ("mcs", "Sidelink MCS", mcs);
  cmd.AddValue ("allocateWholeTb",
                "A grant may carry up to its whole TB at every transmission (false: the per-LC sizes of the "
                "resource selection, as in 5G-LENA)",
                allocateWholeTb);
  cmd.AddValue ("fading", "3GPP fast fading on top of the path loss (false: path loss only, faster)", fading);
  cmd.AddValue ("slRxResyncGapMs", "Sidelink RLC reception resynchronises to a sender after this gap [ms] (0: never, the behaviour before 10/19)", slRxResyncGapMs);
  cmd.Parse (argc, argv);

  NS_ABORT_MSG_IF (centralFrequencyBandSl > 6e9, "centralFrequencyBandSl must be at most 6 GHz");
  NS_ABORT_MSG_IF (poolSize == 0, "poolSize must be positive");

  // per-kind scheduling (index = MsgKind; index 0 unused)
  const size_t numKinds = static_cast<size_t> (MsgKind::Cam) + 1;
  const BearerMode mode = ParseBearerMode (bearerMode);
  std::vector<bool> dynamicByKind (numKinds, false);
  std::vector<uint16_t> rriByKind (numKinds, 0);
  dynamicByKind[static_cast<size_t> (MsgKind::Uplink)] = ParseDynamic ("schedUplink", schedUplink);
  dynamicByKind[static_cast<size_t> (MsgKind::Downlink)] = ParseDynamic ("schedDownlink", schedDownlink);
  dynamicByKind[static_cast<size_t> (MsgKind::V2v)] = ParseDynamic ("schedV2v", schedV2v);
  dynamicByKind[static_cast<size_t> (MsgKind::Cam)] = ParseDynamic ("schedCam", schedCam);
  rriByKind[static_cast<size_t> (MsgKind::Uplink)] = rriUplinkMs > 0 ? rriUplinkMs : reservationPeriod;
  rriByKind[static_cast<size_t> (MsgKind::Downlink)] = rriDownlinkMs > 0 ? rriDownlinkMs : reservationPeriod;
  rriByKind[static_cast<size_t> (MsgKind::V2v)] = rriV2vMs > 0 ? rriV2vMs : reservationPeriod;
  rriByKind[static_cast<size_t> (MsgKind::Cam)] = rriCamMs > 0 ? rriCamMs : reservationPeriod;
  // reservation intervals the resource pool allows (the default list of VaN3Twin's resource pool factory)
  std::list<uint16_t> resourceReservePeriodList = {0, 10, 20, 50, 100, 150, 200, 250, 300, 350, 400, 500, 550, 600,
                                                   750, 1000};
  for (size_t k = 1; k < numKinds; ++k)
    {
      MsgKind kind = static_cast<MsgKind> (k);
      if (dynamicByKind[k])
        {
          rriByKind[k] = 0; // not used by dynamic grants
          continue;
        }
      NS_ABORT_MSG_IF (std::find (resourceReservePeriodList.begin (), resourceReservePeriodList.end (), rriByKind[k]) ==
                               resourceReservePeriodList.end () ||
                           rriByKind[k] == 0,
                       "reservation interval of " << KindName (kind) << " is " << rriByKind[k]
                                                  << " ms; expected one of 10, 20, 50, 100, 150, ..., 600, 750, 1000");
    }
  if (mode == BearerMode::Shared)
    {
      for (size_t k = 2; k < numKinds; ++k)
        {
          NS_ABORT_MSG_IF (dynamicByKind[k] != dynamicByKind[1] || rriByKind[k] != rriByKind[1],
                           "bearerMode shared has one logical channel: give all kinds the same sched* and rri*Ms");
        }
    }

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
  // v1.1: the reservation interval and the HARQ mode are per logical channel (SidelinkInfo), see the bearers below
  nrHelper->SetUeMacTypeId (NrSlUeMac::GetTypeId ());
  nrHelper->SetUeMacAttribute ("EnableSensing", BooleanValue (enableSensing));
  nrHelper->SetUeMacAttribute ("T1", UintegerValue (static_cast<uint8_t> (t1)));
  nrHelper->SetUeMacAttribute ("T2", UintegerValue (t2));
  nrHelper->SetUeMacAttribute ("ActivePoolId", UintegerValue (0));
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
  nrSlHelper->SetNrSlSchedulerTypeId (NrSlUeMacSchedulerFixedMcs::GetTypeId ());
  nrSlHelper->SetUeSlSchedulerAttribute ("Mcs", UintegerValue (mcs));
  nrSlHelper->SetUeSlSchedulerAttribute ("AllocateWholeTb", BooleanValue (allocateWholeTb)); // nr-sl-ue-mac-scheduler-fixed-mcs.patch
  nrSlHelper->PrepareUeForSidelink (allSlUesNetDevices, bwpIdContainer);

  // sidelink pre-configuration
  Ptr<NrSlCommResourcePoolFactory> ptrFactory = Create<NrSlCommResourcePoolFactory> ();
  std::vector<std::bitset<1>> slBitMapVector;
  GetSlBitmapFromString (slBitMap, slBitMapVector);
  NS_ABORT_MSG_IF (slBitMapVector.empty (), "GetSlBitmapFromString failed to generate SL bitmap");
  ptrFactory->SetSlTimeResources (slBitMapVector);
  ptrFactory->SetSlSensingWindow (slSensingWindow);
  ptrFactory->SetSlSelectionWindow (slSelectionWindow);
  ptrFactory->SetSlFreqResourcePscch (10);
  ptrFactory->SetSlSubchannelSize (slSubchannelSize);
  ptrFactory->SetSlMaxNumPerReserve (slMaxNumPerReserve);
  ptrFactory->SetSlResourceReservePeriodList (resourceReservePeriodList);
  ptrFactory->SetSlPsfchPeriod (0); // no HARQ feedback channel: retransmissions are blind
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

  // IP stack and groupcast sidelink bearers (see "Bearers" at the top). Destinations: 225.0.0.0 / L2 id 255, and in
  // perKindDest downlink .1 / 256, v2v .2 / 257, background CAM .3 / 258. Ports: 8000, and in perKindLc 8000 + kind.
  InternetStackHelper internet;
  internet.Install (allSlUes);
  const uint32_t baseDstL2Id = 255;
  const uint32_t baseGroup = Ipv4Address ("225.0.0.0").Get ();
  const uint16_t basePort = 8000;
  std::vector<Ipv4Address> groupByKind (numKinds, Ipv4Address (baseGroup));
  std::vector<uint16_t> portByKind (numKinds, basePort);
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
  if (mode == BearerMode::Shared)
    {
      bearers.push_back ({MsgKind::Uplink, allSlUesNetDevices, allSlUesNetDevices});
    }
  else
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
          size_t k = static_cast<size_t> (b.kind);
          if (mode == BearerMode::PerKindDest)
            {
              groupByKind[k] = Ipv4Address (baseGroup + static_cast<uint32_t> (k) - 1);
            }
          else
            {
              portByKind[k] = static_cast<uint16_t> (basePort + k);
            }
        }
    }
  epcHelper->AssignUeIpv4Address (allSlUesNetDevices);
  Ipv4StaticRoutingHelper ipv4RoutingHelper;
  for (uint32_t u = 0; u < allSlUes.GetN (); ++u)
    {
      Ptr<Ipv4StaticRouting> routing = ipv4RoutingHelper.GetStaticRouting (allSlUes.Get (u)->GetObject<Ipv4> ());
      routing->SetDefaultRoute (epcHelper->GetUeDefaultGatewayAddress (), 1);
    }
  // transmit bearers: one logical channel per entry; receive bearers: one per destination and receiving device
  std::map<uint32_t, std::set<uint32_t>> receiversByDst; // dstL2Id -> indices in allSlUesNetDevices
  std::map<uint32_t, MsgKind> kindOfDst;                 // records: in perKindDest each kind has its own destination
  for (const auto &b : bearers)
    {
      size_t k = static_cast<size_t> (b.kind);
      Ipv4Address group = groupByKind[k];
      SidelinkInfo slInfo;
      slInfo.m_castType = SidelinkInfo::CastType::Groupcast;
      slInfo.m_dstL2Id = baseDstL2Id + (group.Get () - baseGroup);
      if (mode == BearerMode::PerKindDest)
        {
          kindOfDst[slInfo.m_dstL2Id] = b.kind;
        }
      slInfo.m_dynamic = dynamicByKind[k];
      slInfo.m_rri = MilliSeconds (rriByKind[k]);
      slInfo.m_priority = 1;
      slInfo.m_harqEnabled = enableBlindReTx;
      Ptr<LteSlTft> tft = mode == BearerMode::PerKindLc
                              ? Create<LteSlTft> (LteSlTft::Direction::TRANSMIT, group, portByKind[k], slInfo)
                              : Create<LteSlTft> (LteSlTft::Direction::TRANSMIT, group, slInfo);
      nrSlHelper->ActivateNrSlBearer (slBearersActivationTime, b.senders, tft);
      std::cout << "v2-cosim: bearer " << KindName (b.kind) << " -> " << group << ":" << portByKind[k] << " dst "
                << slInfo.m_dstL2Id << " " << (slInfo.m_dynamic ? "dynamic" : "sps") << " rri "
                << rriByKind[k] << " ms, " << b.senders.GetN () << " senders" << std::endl;
      for (uint32_t i = 0; i < b.receivers.GetN (); ++i)
        {
          Ptr<NetDevice> device = b.receivers.Get (i);
          for (uint32_t j = 0; j < allSlUesNetDevices.GetN (); ++j)
            {
              if (allSlUesNetDevices.Get (j) == device)
                {
                  receiversByDst[slInfo.m_dstL2Id].insert (j);
                  break;
                }
            }
        }
    }
  for (const auto &[dstL2Id, indices] : receiversByDst)
    {
      SidelinkInfo slInfo;
      slInfo.m_castType = SidelinkInfo::CastType::Groupcast;
      slInfo.m_dstL2Id = dstL2Id;
      NetDeviceContainer receivers;
      for (uint32_t j : indices)
        {
          receivers.Add (allSlUesNetDevices.Get (j));
        }
      Ptr<LteSlTft> tft =
          Create<LteSlTft> (LteSlTft::Direction::RECEIVE, Ipv4Address (baseGroup + dstL2Id - baseDstL2Id), slInfo);
      nrSlHelper->ActivateNrSlBearer (slBearersActivationTime, receivers, tft);
    }

  // co-simulation: applications, the bridge to v2, and the TraCI client
  V2Cosim::Options options;
  options.stepLength = Seconds (stepLength);
  options.camPeriod = camHz > 0.0 ? Seconds (1.0 / camHz) : Seconds (0.0);
  options.camSize = camSize;
  options.maxLatency = MilliSeconds (maxLatencyMs);
  options.uplinkPhase = uplinkPhase;
  options.v2vPhase = v2vPhase;
  options.phasePeriod = phasePeriodMs > 0.0 ? MicroSeconds (static_cast<int64_t> (phasePeriodMs * 1000.0))
                                            : Seconds (stepLength);
  options.phaseStream = phaseStream;
  if (uplinkPhase || v2vPhase)
    {
      NS_ABORT_MSG_IF (phaseStream < stream, "phaseStream " << phaseStream << " overlaps the streams assigned to the "
                                                            << "NR devices (up to " << stream - 1 << ")");
      std::cout << "v2-cosim: send phases ~ U[0, " << options.phasePeriod.GetMilliSeconds () << " ms) for"
                << (uplinkPhase ? " uplink" : "") << (v2vPhase ? " v2v" : "") << " (stream " << phaseStream << ")"
                << std::endl;
    }
  std::unique_ptr<CommRecords> records;
  if (!recordsPrefix.empty ())
    {
      records = std::make_unique<CommRecords> (static_cast<uint32_t> (maxLatencyMs), numerologyBwpSl);
      for (const auto &[dstL2Id, kind] : kindOfDst)
        {
          records->SetKindOfDst (dstL2Id, kind);
        }
      for (uint32_t i = 0; i < allSlUesNetDevices.GetN (); ++i)
        {
          bool connected = DynamicCast<NrUeNetDevice> (allSlUesNetDevices.Get (i))
                               ->GetMac (0)
                               ->TraceConnectWithoutContext ("SlPscchScheduling",
                                                             MakeCallback (&CommRecords::Scheduled, records.get ()));
          NS_ABORT_MSG_IF (!connected, "cannot connect to the SlPscchScheduling trace of the sidelink MAC");
          // per-kind records (_kinds.csv): every PSSCH transmission, SPS reservations, and receptions at the PHY
          Ptr<NrUeNetDevice> device = DynamicCast<NrUeNetDevice> (allSlUesNetDevices.Get (i));
          Ptr<NrSpectrumPhy> phy = device->GetPhy (0)->GetSpectrumPhy ();
          connected = device->GetMac (0)->TraceConnectWithoutContext (
                          "SlPsschScheduling", MakeCallback (&CommRecords::PsschScheduled, records.get ())) &&
                      device->GetMac (0)->TraceConnectWithoutContext (
                          "SlPscchScheduling", MakeCallback (&CommRecords::PscchReserved, records.get ())) &&
                      phy->TraceConnectWithoutContext ("RxPsschTraceUe",
                                                       MakeCallback (&CommRecords::RxPssch, records.get ())) &&
                      phy->TraceConnectWithoutContext ("SlPscchDecodeFailure",
                                                       MakeCallback (&CommRecords::PscchDecodeFailure, records.get ()));
          NS_ABORT_MSG_IF (!connected, "cannot connect to the per-kind record traces of the sidelink MAC and PHY");
          if (i == poolSize) // the RSU: resources used at the RSU (rsu_used)
            {
              records->SetRsuImsi (device->GetImsi ());
              connected = phy->TraceConnectWithoutContext ("RxPsschTraceUe",
                                                           MakeCallback (&CommRecords::RxPsschAtRsu, records.get ()));
              NS_ABORT_MSG_IF (!connected, "cannot connect to the RxPsschTraceUe trace of the RSU");
            }
        }
    }
  V2Cosim cosim (pool, rsu, groupByKind, portByKind, options, records.get ());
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

  if (records)
    {
      records->Write (recordsPrefix);
    }
  cosim.PrintSummary (std::cout);
  if (!summaryFile.empty ())
    {
      std::ofstream summary (summaryFile, std::ios::app);
      cosim.PrintSummary (summary);
    }
  Simulator::Destroy ();
  return 0;
}
