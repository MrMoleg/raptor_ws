#ifndef SamplerControl_h_
#define SamplerControl_h_

#include "rclcpp/rclcpp.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <string>
#include <array>

#include <can_bridge/VescInterop.hpp>
#include "ros_constants/RosCanConstants.hpp"

#include "can_msgs/msg/frame.hpp"
#include "rex_interfaces/msg/sampler_can_cmd.hpp"
#include "rex_interfaces/msg/rover_status.hpp"
#include "rex_interfaces/msg/battery_info.hpp"

extern "C"
{
#include <libVescCan/VESC.h>
}

using SamplerCmdMsg = rex_interfaces::msg::SamplerCanCmd;
using RoverStatusMsg = rex_interfaces::msg::RoverStatus;
using BatteryInfoMsg = rex_interfaces::msg::BatteryInfo;
using CanFrame = can_msgs::msg::Frame;

class SamplerControl : public rclcpp::Node
{
public:
	SamplerControl(const rclcpp::NodeOptions & options);

private:
    void handleSamplerCmd(const SamplerCmdMsg::ConstSharedPtr &samplerCmd);
    void handleRoverStatus(const RoverStatusMsg::ConstSharedPtr &roverStatusMsg);
    void handleBatteryInfo(const BatteryInfoMsg::ConstSharedPtr &msg);

	bool isSamplerMode(const RoverStatusMsg::ConstSharedPtr &msg);
	void stopSampler(); 

    void handleTimerClb();
	void publishSamplerData();
	void publish(const VESC_CommandFrame *arr, int arr_size);

	CanFrame encodeSampler(const VESC_CommandFrame& command);

	rclcpp::Publisher<CanFrame>::SharedPtr mRawCanPub;	   /**< ROS publisher for raw CAN messages. */
	rclcpp::Subscription<SamplerCmdMsg>::SharedPtr mSamplerCmdSub; /**< ROS subscriber for SamplerControl messages. */
	rclcpp::Subscription<RoverStatusMsg>::SharedPtr mRoverStatusSub;   
    rclcpp::Subscription<BatteryInfoMsg>::SharedPtr mBatteryInfoSub;

    SamplerCmdMsg::ConstSharedPtr mLastSamplerCmd;
    RoverStatusMsg::ConstSharedPtr mLastRoverStatus;
    BatteryInfoMsg::ConstSharedPtr mLastBatteryInfo;

	static constexpr uint16_t SAMPLER_MODE_MASK = 
		RoverStatusMsg::CONTROL_MODE_DEEP_SAMPLER | 
		RoverStatusMsg::CONTROL_MODE_SURFACE_SAMPLER |
		RoverStatusMsg::CONTROL_MODE_DEEP_SAMPLER_AUTONOMY | 
		RoverStatusMsg::CONTROL_MODE_SURFACE_SAMPLER_AUTONOMY;

	rclcpp::TimerBase::SharedPtr mTimer;
	rclcpp::Time mProbeDisableTimestamp;
	VESC_CommandFrame temp_vesc_container[8];
	bool sampler_in_stop = false;
};

#endif // SamplerControl_h_
