#ifndef FER_MSGS_SERVICE_CLIENT_HPP
#define FER_MSGS_SERVICE_CLIENT_HPP

#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>

namespace fer {
namespace detail {

// Foxy exposes request IDs through rcl but its rclcpp client cannot discard a
// timed-out future. Track the response here so a timeout can release it without
// changing the ROS client that orders motion and stop requests.
template <class Service> class LegacyServiceClient : public rclcpp::Client<Service> {
    using Base = rclcpp::Client<Service>;
    using SharedResponse = typename Base::SharedResponse;

public:
    using Request = typename Service::Request;
    using SharedPtr = std::shared_ptr<LegacyServiceClient>;
    using Base::Base;

    struct FutureAndRequestId : std::future<SharedResponse> {
        std::int64_t request_id;
    };

    FutureAndRequestId async_send_request(const typename Base::SharedRequest& request)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        std::int64_t requestId;
        const rcl_ret_t result = rcl_send_request(this->get_client_handle().get(), request.get(), &requestId);
        if (result != RCL_RET_OK) {
            rclcpp::exceptions::throw_from_rcl_error(result, "failed to send request");
        }
        return { pending_.try_emplace(requestId).first->second.get_future(), requestId };
    }

    void handle_response(std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<void> response) override
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        auto pending = pending_.extract(header->sequence_number);
        if (!pending.empty()) {
            pending.mapped().set_value(std::static_pointer_cast<typename Service::Response>(response));
        }
    }

    bool remove_pending_request(const FutureAndRequestId& request)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        return pending_.erase(request.request_id) != 0;
    }

private:
    std::mutex mutex_;
    std::map<std::int64_t, std::promise<SharedResponse>> pending_;
};

template <class Service, class = void> struct ServiceClientType {
    using type = LegacyServiceClient<Service>;
};

template <class Service>
struct ServiceClientType<Service, std::void_t<typename rclcpp::Client<Service>::FutureAndRequestId>> {
    using type = rclcpp::Client<Service>;
};

}

template <class Service> using ServiceClient = typename detail::ServiceClientType<Service>::type;

template <class Service>
std::shared_ptr<ServiceClient<Service>> CreateServiceClient(rclcpp::Node& node, const std::string& serviceName)
{
    if constexpr (std::is_same_v<ServiceClient<Service>, rclcpp::Client<Service>>) {
        return node.create_client<Service>(serviceName);
    } else {
        auto options = rcl_client_get_default_options();
        auto client = std::make_shared<ServiceClient<Service>>(
            node.get_node_base_interface().get(), node.get_node_graph_interface(), serviceName, options);
        node.get_node_services_interface()->add_client(client, nullptr);
        return client;
    }
}

}

#endif
