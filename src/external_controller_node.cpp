/**
 * @file   external_controller_node.cpp
 * @brief  ROS 2 composable node that bridges an IDClient TCP connection to the
 *         rv2 ControlSignalManager as an external joystick (Joy) source.
 *
 * The node connects to a remote ID server using IDClient, receives multiplexed
 * joystick data encoded as a JSON payload, and republishes individual
 * sensor_msgs/Joy messages through a ControlSignalManager (CSM) channel so the
 * rv2 control stack can arbitrate them alongside other control sources.
 *
 * Key responsibilities:
 *  - Register a Joy ControlSignalSource with the configured CSM server.
 *  - Maintain a persistent IDClient TCP connection with automatic reconnection.
 *  - Decode incoming JSON frames (joys / axes / buttons arrays) into Joy messages.
 *  - Round-robin publish individual Joy messages at the configured send rate.
 *  - Enforce an inactivity timeout that clears stale joystick data when the
 *    remote side goes silent.
 *
 * Parameters (see config/external_controller.yaml for defaults):
 *  server_name                  – Name of the target CSM server.
 *  csm_name                     – Name of this node's ControlSignalManager.
 *  channel_name                 – CSM channel used to publish Joy signals.
 *  priority                     – Source priority for CSM arbitration (0–127).
 *  timeout_ms                   – Control signal timeout in milliseconds.
 *  disconnect_timeout_ms        – Disconnect detection timeout in milliseconds.
 *  send_rate_ms                 – Publish period in milliseconds.
 *  csm_status_timer_interval_ms – CSM status reporting interval in milliseconds.
 *  external_host_ip             – IP address or hostname of the IDClient server.
 *  external_port                – TCP port of the IDClient server.
 *  external_id                  – Device ID used to register with the IDClient server.
 *  external_timeout_ms          – Remote signal inactivity timeout in milliseconds.
 *  reconnect_ms                 – IDClient reconnect / heartbeat interval in milliseconds.
 */

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <rv2_interfaces/msg/control_signal_const.hpp>
#include <rv2_interfaces/msg/control_signal_info.hpp>
#include "rv2_control_signal_transport/control_signal_manager.h"

#include <sensor_msgs/msg/joy.hpp>

#include "IDClient.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>


using Joy   = sensor_msgs::msg::Joy;
namespace CSC = rv2_interfaces::msg;

using rv2_interfaces::ControlSignalManager;
using rv2_interfaces::ControlSignalSource;


// ── Joystick map entry ────────────────────────────────────────────────────────

struct JoyEntry
{
    Joy  msg;      // latest Joy message
    bool is_new = false;  // true when updated but not yet sent
};


// ── Node ──────────────────────────────────────────────────────────────────────

class ExternalControllerNode : public rclcpp::Node
{
public:
    explicit ExternalControllerNode(const rclcpp::NodeOptions & options)
        : Node("external_controller", options)
    {
        // ── Declare & read parameters ─────────────────────────────────────────
        declare_parameter<std::string>("server_name",                  "control_server");
        declare_parameter<std::string>("csm_name",                     "external_controller");
        declare_parameter<std::string>("channel_name",                 "external_control");
        declare_parameter<int64_t>    ("priority",                     50LL);
        declare_parameter<int64_t>    ("timeout_ms",                   2000LL);
        declare_parameter<int64_t>    ("disconnect_timeout_ms",        10000LL);
        declare_parameter<int64_t>    ("send_rate_ms",                 50LL);
        declare_parameter<int64_t>    ("csm_status_timer_interval_ms", 1000LL);
        declare_parameter<std::string>("external_host_ip",             "");
        declare_parameter<std::string>("external_port",                "");
        declare_parameter<std::string>("external_id",                  "");
        declare_parameter<int64_t>    ("external_timeout_ms",          2000LL);
        declare_parameter<int64_t>    ("reconnect_ms",                 2000LL);

        serverName_          = get_parameter("server_name").as_string();
        csmName_             = get_parameter("csm_name").as_string();
        channelName_         = get_parameter("channel_name").as_string();
        priority_            = static_cast<int8_t>(get_parameter("priority").as_int());
        timeoutNs_           = get_parameter("timeout_ms").as_int() * 1'000'000LL;
        disconnectNs_        = get_parameter("disconnect_timeout_ms").as_int() * 1'000'000LL;
        sendRateMs_          = get_parameter("send_rate_ms").as_int();
        const int64_t csmStatusMs = get_parameter("csm_status_timer_interval_ms").as_int();

        extHost_             = get_parameter("external_host_ip").as_string();
        extPort_             = get_parameter("external_port").as_string();
        extID_               = get_parameter("external_id").as_string();
        extTimeoutMs_        = get_parameter("external_timeout_ms").as_int();
        reconnectMs_         = get_parameter("reconnect_ms").as_int();

        sendFreqHz_ = (sendRateMs_ > 0)
            ? (1000.0f / static_cast<float>(sendRateMs_)) : 0.0f;

        // ── CSM (advertises service servers immediately) ───────────────────────
        csm_ = std::make_unique<ControlSignalManager>(this, csmName_, csmStatusMs);

        // ── Log all parameters ────────────────────────────────────────────────
        {
            const auto names = list_parameters({}, 0).names;
            const auto params = get_parameters(names);
            std::string param_log = "[ExtCtrl] Parameters:";
            for (const auto & p : params)
                param_log += "\n  " + p.get_name() + " = " + p.value_to_string();
            RCLCPP_INFO(get_logger(), "%s", param_log.c_str());
        }

        // ── Deferred init — registerSource() blocks on a service call; it must
        //    run after the executor is spinning and must not block an executor
        //    thread.  A 500 ms one-shot timer kicks off the init std::thread. ──
        initTimer_ = create_wall_timer(
            std::chrono::milliseconds(500),
            [this]() {
                initTimer_->cancel();
                initThread_ = std::thread([this]() { _init(); });
            });
    }

    ~ExternalControllerNode()
    {
        exitF_.store(true);

        // Stop the IDClient management thread first; it may be mid-connect.
        if (idclientThread_.joinable())
            idclientThread_.join();

        // Destroy the IDClient — its destructor joins the receive thread.
        // Any in-flight _onRecvMsg call checks exitF_ and returns early,
        // or completes safely because `this` is still alive at this point.
        _destroyIDClient();

        // Wait for deferred init to finish (it may be mid-registration).
        if (initThread_.joinable())
            initThread_.join();
    }

private:
    // ── Deferred initialisation (runs in initThread_) ─────────────────────────

    void _init()
    {
        const std::string type = CSC::ControlSignalConst::CONTROL_SIGNAL_TYPE_JOY;

        if (!_registerSource(channelName_, type)) {
            RCLCPP_ERROR(get_logger(),
                "[ExtCtrl] Failed to register Joy source with server '%s'. Aborting.",
                serverName_.c_str());
            return;
        }

        // Periodic publish timer.
        sendTimer_ = create_wall_timer(
            std::chrono::milliseconds(sendRateMs_),
            [this]() { _sendTimerCb(); });

        // IDClient lifecycle thread — runs independently of the ROS executor.
        idclientThread_ = std::thread([this]() { _idclientThreadFn(); });

        RCLCPP_INFO(get_logger(),
            "[ExtCtrl] Ready. Mode: Joy  channel: '%s'  server: '%s'",
            channelName_.c_str(), serverName_.c_str());
    }

    bool _registerSource(const std::string & channel, const std::string & type)
    {
        CSC::ControlSignalInfo info;
        info.target_csm_name        = serverName_;
        info.control_signal_mode    = CSC::ControlSignalConst::CONTROL_SIGNAL_MODE_TOPIC;
        info.control_signal_type    = type;
        info.channel_name           = channel;
        info.send_freq_hz           = sendFreqHz_;
        info.timeout_ns             = timeoutNs_;
        info.disconnect_timeout_ns  = disconnectNs_;
        info.use_keep_alive         = false;
        info.keep_alive_interval_ns = 0;
        info.priority               = priority_;

        const bool ok = csm_->registerSource(info, /*timeoutMs=*/5000);
        if (ok)
            RCLCPP_INFO(get_logger(),
                "[ExtCtrl] Registered %-6s source: ch='%s' → server='%s'",
                type.c_str(), channel.c_str(), serverName_.c_str());
        else
            RCLCPP_WARN(get_logger(),
                "[ExtCtrl] Could not register %s source with server '%s'",
                type.c_str(), serverName_.c_str());
        return ok;
    }

    // ── IDClient lifecycle thread ─────────────────────────────────────────────

    void _idclientThreadFn()
    {
        while (!exitF_.load())
        {
            if (!idclientReady_.load())
                _connectIDClient();
            else
                _heartbeatIDClient();

            // Sleep reconnectMs_ in short chunks so exitF_ is checked promptly.
            for (int64_t slept = 0; slept < reconnectMs_ && !exitF_.load(); slept += 100)
                std::this_thread::sleep_for(std::chrono::milliseconds(
                    std::min(int64_t{100}, reconnectMs_ - slept)));
        }
    }

    void _connectIDClient()
    {
        try {
            IDServerProp prop(extHost_, extPort_, PACKET_HEADER_SIZE, PACKET_PAYLOAD_SIZE);
            auto client = std::make_unique<IDClient>(prop);

            // The receive callback captures `this`; safe because this callback is
            // called from the IDClient's receive thread, which is joined before
            // `this` is destroyed (see destructor ordering above).
            client->setRecvMsgEventHandler(
                [this](IDClient* idc, std::string from, std::string msg) {
                    _onRecvMsg(idc, from, msg);
                }, true);

            client->connToServer();
            client->regToServer(extID_);

            if (client->isServerConn()) {
                std::lock_guard<std::mutex> lk(idclientMtx_);
                idclient_ = std::move(client);
                idclientReady_.store(true);
                RCLCPP_INFO(get_logger(),
                    "[ExtCtrl] IDClient connected to %s:%s as '%s'",
                    extHost_.c_str(), extPort_.c_str(), extID_.c_str());
            } else {
                RCLCPP_WARN(get_logger(),
                    "[ExtCtrl] IDClient failed to connect to %s:%s",
                    extHost_.c_str(), extPort_.c_str());
            }
        } catch (...) {
            RCLCPP_WARN(get_logger(),
                "[ExtCtrl] IDClient exception during connect attempt.");
        }
    }

    void _heartbeatIDClient()
    {
        try {
            std::lock_guard<std::mutex> lk(idclientMtx_);
            if (idclient_)
                idclient_->requestIDTableFromServer();
        } catch (const IDClientException& e) {
            RCLCPP_WARN(get_logger(),
                "[ExtCtrl] IDClient heartbeat failed (err %d). Reconnecting.", e);
            _destroyIDClient();
        } catch (...) {
            RCLCPP_WARN(get_logger(),
                "[ExtCtrl] IDClient heartbeat exception. Reconnecting.");
            _destroyIDClient();
        }
    }

    void _destroyIDClient()
    {
        // Move the client out under the lock, then destroy it outside so the
        // destructor (which joins the receive thread) does not run while holding
        // idclientMtx_.
        std::unique_ptr<IDClient> old;
        {
            std::lock_guard<std::mutex> lk(idclientMtx_);
            idclientReady_.store(false);
            old = std::move(idclient_);
        }
        // IDClient destructor runs here, joining the receive thread.
    }

    // ── IDClient receive callback (IDClient receive thread) ───────────────────

    void _onRecvMsg(IDClient* idc, const std::string& from, const std::string& msg)
    {
        if (exitF_.load()) return;
        if (msg.empty()) return;
        _decodeAndStore(idc, from, msg);
    }

    void _decodeAndStore(IDClient* /*idc*/, const std::string& /*from*/, const std::string& msg)
    {
        nlohmann::json j;
        try {
            j = nlohmann::json::parse(msg);
        } catch (const nlohmann::json::exception& e) {
            RCLCPP_WARN(get_logger(),
                "[ExtCtrl] JSON parse error: %s", e.what());
            return;
        }

        try {
            const auto& joys_arr    = j.at("joys");
            const auto& axes_arr    = j.at("axes");
            const auto& buttons_arr = j.at("buttons");

            for (const auto& jinfo : joys_arr) {
                const std::string  frame_id = jinfo.at("frame_id").get<std::string>();
                const std::size_t  axes_off = jinfo.at("axes_offset").get<std::size_t>();
                const std::size_t  axes_len = jinfo.at("axes_length").get<std::size_t>();
                const std::size_t  btn_off  = jinfo.at("buttons_offset").get<std::size_t>();
                const std::size_t  btn_len  = jinfo.at("buttons_length").get<std::size_t>();

                Joy joy;
                joy.header.frame_id = frame_id;
                joy.header.stamp = this->now();
                joy.axes.resize(axes_len, 0.0f);
                for (std::size_t i = 0; i < axes_len && (axes_off + i) < axes_arr.size(); ++i)
                    joy.axes[i] = axes_arr[axes_off + i].get<float>();

                joy.buttons.resize(btn_len, 0);
                for (std::size_t i = 0; i < btn_len && (btn_off + i) < buttons_arr.size(); ++i)
                    joy.buttons[i] = buttons_arr[btn_off + i].get<int>();

                {
                    std::lock_guard<std::mutex> lk(swStateMtx_);
                    JoyEntry& entry = joyMap_[frame_id];
                    entry.msg    = std::move(joy);
                    entry.is_new = true;
                }
            }

            {
                std::lock_guard<std::mutex> lk(swStateMtx_);
                lastRecvTs_ = std::chrono::steady_clock::now();
            }
        } catch (const nlohmann::json::exception& e) {
            RCLCPP_WARN(get_logger(),
                "[ExtCtrl] JSON decode error: %s", e.what());
        }
    }

    // ── Periodic publish (ROS executor thread) ────────────────────────────────

    void _sendTimerCb()
    {
        // Check remote signal timeout.
        {
            std::lock_guard<std::mutex> lk(swStateMtx_);
            if (!joyMap_.empty()) {
                const auto elapsed = std::chrono::steady_clock::now() - lastRecvTs_;
                if (elapsed > std::chrono::milliseconds(extTimeoutMs_)) {
                    RCLCPP_WARN(get_logger(),
                        "[ExtCtrl] Remote signal timeout. Clearing joy data.");
                    joyMap_.clear();
                    nextJoyKey_.clear();
                }
            }
        }

        auto base = csm_->getSource(channelName_);
        if (!base) return;

        // Joy mode: round-robin through joyMap_, one device per tick.
        // Only sends entries flagged as new; skips stale ones.
        auto* src = dynamic_cast<ControlSignalSource<Joy>*>(base.get());
        if (!src) return;
        Joy joy;
        bool hasNew = false;
        {
            std::lock_guard<std::mutex> lk(swStateMtx_);
            if (joyMap_.empty()) return;

            // Find the starting position, falling back to begin() if the
            // stored cursor key is no longer in the map.
            auto cursor = joyMap_.find(nextJoyKey_);
            if (cursor == joyMap_.end())
                cursor = joyMap_.begin();

            // Walk at most one full lap to find the next new entry.
            const auto startKey = cursor->first;
            do {
                JoyEntry& entry = cursor->second;
                ++cursor;
                if (cursor == joyMap_.end())
                    cursor = joyMap_.begin();
                if (entry.is_new) {
                    joy          = entry.msg;
                    entry.is_new = false;
                    hasNew       = true;
                    nextJoyKey_  = cursor->first;
                    break;
                }
            } while (cursor->first != startKey);
        }
        bool cmdOk = false;
        if (!hasNew) return;
        src->send(joy, cmdOk);
    }

    // ── Parameters ────────────────────────────────────────────────────────────
    std::string serverName_;
    std::string csmName_;
    std::string channelName_;
    int8_t      priority_         = 50;
    int64_t     timeoutNs_        = 2'000'000'000LL;
    int64_t     disconnectNs_     = 10'000'000'000LL;
    int64_t     sendRateMs_       = 50;
    float       sendFreqHz_       = 20.0f;

    std::string extHost_;
    std::string extPort_;
    std::string extID_;
    int64_t     extTimeoutMs_     = 2000;
    int64_t     reconnectMs_      = 2000;

    // ── CSM ───────────────────────────────────────────────────────────────────
    std::unique_ptr<ControlSignalManager> csm_;

    // ── IDClient state ────────────────────────────────────────────────────────
    std::mutex              idclientMtx_;
    std::unique_ptr<IDClient> idclient_;
    std::atomic<bool>       idclientReady_{false};

    // ── Shared joystick state ─────────────────────────────────────────────────
    std::mutex                            swStateMtx_;
    std::map<std::string, JoyEntry>       joyMap_;         // {frame_id → JoyEntry}
    std::string                           nextJoyKey_;     // round-robin cursor
    std::chrono::steady_clock::time_point lastRecvTs_;

    // ── ROS timers & threads ──────────────────────────────────────────────────
    rclcpp::TimerBase::SharedPtr sendTimer_;
    rclcpp::TimerBase::SharedPtr initTimer_;
    std::thread                  initThread_;
    std::thread                  idclientThread_;
    std::atomic<bool>            exitF_{false};
};

RCLCPP_COMPONENTS_REGISTER_NODE(ExternalControllerNode)
