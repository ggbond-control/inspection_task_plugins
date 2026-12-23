#pragma once

#include <yaml-cpp/yaml.h>

#include <atomic>
#include <chrono>
#include <iomanip>
#include <nlohmann/json.hpp>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>

namespace inspection_task_hub
{

    // Optional route identity and liveness only; no map or navigation adapter.
    class TrafficGate
    {
    public:
        TrafficGate()
        {
            std::random_device source;
            std::ostringstream value;
            value << std::hex << std::setfill('0');
            for (int i = 0; i < 4; ++i)
                value << std::setw(8) << source();
            instance_id_ = value.str();
        }
        nlohmann::json capabilities() const
        {
          return {{"instance_id", instance_id_}, {"owned_pause", true}, {"runtime_insertion", true}, {"region_observation", true}};
        }
        const std::string &instance_id() const { return instance_id_; }
        void configure(const YAML::Node& marker, const std::string &route_name)
        {
            enabled_ = false;
            context = nlohmann::json::object();
            sequence = 0;
            last_command = nlohmann::json();
            pause_confirmed = false;
            completion_authorized = false;
            if (!marker.IsDefined())
                return;
            const auto value = marker["context"];
            if (!value.IsDefined() || !value.IsMap())
                throw std::runtime_error("traffic context must be an object");
            for (const std::string key : {"round_id", "request_id", "reset_id", "robot", "session", "taskhub_instance", "owner"})
            {
                if (!value[key].IsScalar())
                    throw std::runtime_error("traffic context missing " + key);
                context[key] = value[key].as<std::string>();
                if (key != "reset_id" && (context[key].get<std::string>().empty() || context[key].get<std::string>().size() > 256))
                    throw std::runtime_error("invalid traffic context " + key);
            }
            context["revision"] = value["revision"].as<int>();
            if (context["revision"].get<int>() < 1 || context["taskhub_instance"] != instance_id_ || context["request_id"] != route_name)
                throw std::runtime_error("traffic context/TaskHub instance mismatch");
            deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            enabled_ = true;
        }
        bool enabled() const { return enabled_; }

        nlohmann::json context = nlohmann::json::object();
        nlohmann::json last_command;
        uint64_t sequence = 0;
        uint64_t observation_sequence = 0;
        bool last_success = false;
        std::string last_reason;
        bool pause_confirmed = false;
        std::atomic<bool> completion_authorized{false};
        std::chrono::steady_clock::time_point deadline{};

    private:
        bool enabled_ = false;
        std::string instance_id_;
    };
} // namespace inspection_task_hub
