#include <gtest/gtest.h>
#include "traffic/traffic_gate.hpp"

using inspection_task_hub::TrafficGate;

TEST(TrafficGate, CapabilitiesDescribeOwnershipWithoutProtocolNegotiation)
{
    TrafficGate a, b;
    const auto value = a.capabilities();
    EXPECT_EQ(value.size(), 4u);
    EXPECT_TRUE(value["region_observation"].get<bool>());
    EXPECT_TRUE(value["owned_pause"].get<bool>());
    EXPECT_TRUE(value["runtime_insertion"].get<bool>());
    EXPECT_EQ(value, a.capabilities());
    EXPECT_NE(value["instance_id"], b.capabilities()["instance_id"]);
}

TEST(TrafficGate, OrdinaryRoutesDisableTheOptionalGate)
{
    TrafficGate gate;
    EXPECT_NO_THROW(gate.configure(YAML::Node(YAML::NodeType::Undefined), "ordinary"));
    EXPECT_FALSE(gate.enabled());
}

TEST(TrafficGate, ExecutionContextIsCheckedBeforeEnabling)
{
    TrafficGate gate;
    YAML::Node marker;
    marker["context"]["round_id"] = "round";
    marker["context"]["request_id"] = "request";
    marker["context"]["reset_id"] = "";
    marker["context"]["robot"] = "dog";
    marker["context"]["session"] = "boot";
    marker["context"]["owner"] = "owner";
    marker["context"]["revision"] = 1;
    marker["context"]["taskhub_instance"] = "another-hub";
    EXPECT_ANY_THROW(gate.configure(marker, "request"));
    EXPECT_FALSE(gate.enabled());
    marker["context"]["taskhub_instance"] = gate.instance_id();
    EXPECT_NO_THROW(gate.configure(marker, "request"));
    EXPECT_TRUE(gate.enabled());
    gate.configure(YAML::Node(YAML::NodeType::Undefined), "ordinary");
    EXPECT_FALSE(gate.enabled());
}
