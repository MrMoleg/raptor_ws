#ifndef SamplerStatusForwarder_h_
#define SamplerStatusForwarder_h_

#include "rclcpp/rclcpp.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <boost/shared_ptr.hpp>

#include <ros_constants/RosCanConstants.hpp>
#include <can_bridge/VescInterop.hpp>

#include <can_msgs/msg/frame.hpp>
#include <rex_interfaces/msg/sampler_can_status.hpp>

extern "C"
{
#include <libVescCan/VESC.h>
}

class SamplerStatusForwarder : public rclcpp::Node
{
public:
	SamplerStatusForwarder(const rclcpp::NodeOptions & options);

private:
	void samplerStatusGrabber(const can_msgs::msg::Frame::ConstSharedPtr &frame);
	void statusPublisher();

	void newStatus8(VESC_Status_8 &status8);

	VESC_Status_8 mStatus8;
	double platform_pos;
	double platform_rpm;
	bool platform_update = false;
	double drill_pos;
	double drill_rpm;
	bool drill_update = false;
	double drill_rot_rpm;
	double drill_current;
	bool drill_rot_update = false;
	double container_pos;
	double container_rpm;
	bool container_update = false;
	double vacuum_rpm;
	bool vacuum_update = false;
	double brush_rpm;
	bool brush_update = false;
	double clamp_pos;
	bool clamp_update = false;
	bool mStatus8Fresh = false;

	rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr mSamplerStatusGrabber;
	rclcpp::Publisher<rex_interfaces::msg::SamplerCanStatus>::SharedPtr mSamplerCanStatusPublisher;
	rclcpp::TimerBase::SharedPtr mTimer;

};

#endif // SamplerStatusForwarder_h_
