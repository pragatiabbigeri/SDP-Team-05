
#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/applications-module.h"
#include "ns3/flow-monitor-module.h"

#include <fstream>
#include <string>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("V2XMec");

int main(int argc, char *argv[])
{
    double simTime = 10.0;
    uint32_t packetSize = 256;
    double packetInterval = 0.1;

    CommandLine cmd(__FILE__);
    cmd.AddValue("simTime", "Simulation duration in seconds", simTime);
    cmd.AddValue("packetSize", "Packet size in bytes", packetSize);
    cmd.AddValue("packetInterval", "Interval between packets", packetInterval);
    cmd.Parse(argc, argv);

    NodeContainer nodes;
    nodes.Create(2); // Vehicle and MEC edge server

    PointToPointHelper link;
    link.SetDeviceAttribute("DataRate", StringValue("10Mbps"));
    link.SetChannelAttribute("Delay", StringValue("5ms"));

    NetDeviceContainer devices = link.Install(nodes);

    InternetStackHelper internet;
    internet.Install(nodes);

    Ipv4AddressHelper address;
    address.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer interfaces = address.Assign(devices);

    uint16_t port = 9000;

    PacketSinkHelper sinkHelper(
        "ns3::UdpSocketFactory",
        InetSocketAddress(Ipv4Address::GetAny(), port));

    ApplicationContainer sinkApps = sinkHelper.Install(nodes.Get(1));
    sinkApps.Start(Seconds(0.0));
    sinkApps.Stop(Seconds(simTime));

    OnOffHelper client(
        "ns3::UdpSocketFactory",
        InetSocketAddress(interfaces.GetAddress(1), port));

    client.SetAttribute("DataRate", StringValue("20kbps"));
    client.SetAttribute("PacketSize", UintegerValue(packetSize));
    client.SetAttribute(
        "OnTime",
        StringValue("ns3::ConstantRandomVariable[Constant=1]"));
    client.SetAttribute(
        "OffTime",
        StringValue("ns3::ConstantRandomVariable[Constant=0]"));

    client.SetAttribute(
        "PacketInterval",
        TimeValue(Seconds(packetInterval)));

    ApplicationContainer clientApps = client.Install(nodes.Get(0));
    clientApps.Start(Seconds(1.0));
    clientApps.Stop(Seconds(simTime - 0.1));

    FlowMonitorHelper flowHelper;
    Ptr<FlowMonitor> monitor = flowHelper.InstallAll();

    Simulator::Stop(Seconds(simTime));
    Simulator::Run();

    monitor->CheckForLostPackets();

    monitor->SerializeToXmlFile(
        "v2x-flow-monitor.xml", true, true);

    Ptr<Ipv4FlowClassifier> classifier =
        DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier());

    std::ofstream csv("v2x-network-results.csv");
    csv << "FlowId,TxPackets,RxPackets,LostPackets,MeanDelayMs\n";

    for (const auto &flow : monitor->GetFlowStats())
    {
        const auto &stats = flow.second;

        double meanDelayMs = 0.0;
        if (stats.rxPackets > 0)
        {
            meanDelayMs =
                1000.0 * stats.delaySum.GetSeconds() / stats.rxPackets;
        }

        csv << flow.first << ","
            << stats.txPackets << ","
            << stats.rxPackets << ","
            << stats.lostPackets << ","
            << meanDelayMs << "\n";
    }

    csv.close();

    Simulator::Destroy();

    std::cout << "V2X MEC network simulation completed.\n";
    std::cout << "Results: v2x-network-results.csv\n";
    std::cout << "Flow monitor: v2x-flow-monitor.xml\n";

    return 0;
}
