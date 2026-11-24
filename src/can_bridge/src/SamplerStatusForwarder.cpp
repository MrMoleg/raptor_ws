#include <can_bridge/SamplerStatusForwarder.hpp>

SamplerStatusForwarder::SamplerStatusForwarder(const rclcpp::NodeOptions & options) : Node("sampler_status_forwarder", options)
{
	const rclcpp::QoS qos = rclcpp::QoS(rclcpp::KeepLast(256));

	mSamplerStatusGrabber = this->create_subscription<can_msgs::msg::Frame>(
		RosCanConstants::RosTopics::can_raw_RX, qos,
		std::bind(&SamplerStatusForwarder::samplerStatusGrabber, this, std::placeholders::_1));

    mSamplerCanStatusPublisher = this->create_publisher<rex_interfaces::msg::SamplerCanStatus>(
		RosCanConstants::RosTopics::can_sampler_state, qos);
	
	mTimer = this->create_timer(std::chrono::milliseconds(100), std::bind(&SamplerStatusForwarder::statusPublisher, this));
}

void SamplerStatusForwarder::samplerStatusGrabber(const can_msgs::msg::Frame::ConstSharedPtr &frame)
{
	auto rf = VescInterop::rosToVesc(*frame);

	VESC_Status_1 status1;
	VESC_Status_7 status7;
	if(!(rf.vescID >= 0x80 && rf.vescID <=87)){
		return;
	}

	switch (rf.vescID)
	{
	case 0x80:												//RosCanConstants::VescIds::sampler_platform
		VESC_ZeroMemory(&status1, sizeof(status1));
		VESC_ZeroMemory(&status7, sizeof(status7));
	 	if(VESC_convertRawToStatus1(&status1, &rf)){
			platform_rpm = status1.erpm;
			platform_update = true;
			break;
		}
		if(VESC_convertRawToStatus7(&status7, &rf)){
			platform_pos = status7.precisePos;
			platform_update = true;
			break;
		}
	break;
	case 0x81:												//RosCanConstants::VescIds::sampler_drill
		VESC_ZeroMemory(&status1, sizeof(status1));
		VESC_ZeroMemory(&status7, sizeof(status7));
	 	if(VESC_convertRawToStatus1(&status1, &rf)){
			drill_rpm = status1.erpm;
			drill_update = true;
			break;
		}
		if(VESC_convertRawToStatus7(&status7, &rf)){
			drill_pos = status7.precisePos;
			drill_update = true;
			break;
		}
	break;
	case 0x82:												//RosCanConstants::VescIds::sampler_drill_rotor
		VESC_ZeroMemory(&status1, sizeof(status1));
		VESC_ZeroMemory(&status7, sizeof(status7));
	 	if(VESC_convertRawToStatus1(&status1, &rf)){
			drill_rot_rpm = status1.erpm;
			drill_current = status1.current;
			drill_rot_update = true;
			break;
		}
	break;
		// if(VESC_convertRawToStatus7(&status7, &rf)){
		// 	drill_rot_pos = status7.precisePos;
		// 	drill_rot_update = true;
		// 	break;
		// }
	case 0x83:												//RosCanConstants::VescIds::sampler_drill_rotor
		VESC_ZeroMemory(&status1, sizeof(status1));
		VESC_ZeroMemory(&status7, sizeof(status7));
	 	if(VESC_convertRawToStatus1(&status1, &rf)){
			container_rpm = status1.erpm;
			container_update = true;
			break;
		}
		if(VESC_convertRawToStatus7(&status7, &rf)){
			container_pos = status7.precisePos;
			container_update = true;
			break;
		}
	break;
	case 0x85:												//RosCanConstants::VescIds::sampler_vacuum
		VESC_ZeroMemory(&status1, sizeof(status1));
	 	if(VESC_convertRawToStatus1(&status1, &rf)){
			vacuum_rpm = status1.erpm;
			vacuum_update = true;
			break;
		}
	break;
	case 0x86:												//RosCanConstants::VescIds::sampler_vacuum_brush
		VESC_ZeroMemory(&status1, sizeof(status1));
	 	if(VESC_convertRawToStatus1(&status1, &rf)){
			brush_rpm = status1.erpm;
			brush_update = true;
			break;
		}
	break;
	case 0x87:												//RosCanConstants::VescIds::sampler_clamp
		VESC_ZeroMemory(&status7, sizeof(status7));
	 	if(VESC_convertRawToStatus7(&status7, &rf)){
			clamp_pos = status7.precisePos;
			clamp_update = true;
			break;
		}
	break;
		
	};
		

	// if (frame->id != 0x1E83) return;

	// switch (rf.command)
	// {
	// case VESC_COMMAND_STATUS_8:
	// 	VESC_Status_8 status8;
	// 	VESC_ZeroMemory(&status8, sizeof(status8));
	// 	VESC_convertRawToStatus8(&status8, &rf);
	// 	newStatus8(status8);
	// 	break;
	// default:
	// 	return;
	// };

}

void SamplerStatusForwarder::newStatus8(VESC_Status_8 &status8)
{
	mStatus8 = status8;
	mStatus8Fresh = true;
}

void SamplerStatusForwarder::statusPublisher()
{
	if (!mStatus8Fresh)
		return;

	rex_interfaces::msg::SamplerCanStatus status;

	if (platform_update){
		status.actuator_id[0] = RosCanConstants::VescIds::sampler_platform;
		status.positions[0] = platform_pos;
		status.velocities[0] = platform_rpm;
		platform_update = false;
	}
	if (drill_update){
		status.actuator_id[1] = RosCanConstants::VescIds::sampler_drill;
		status.positions[1] = drill_pos;
		status.velocities[1] = drill_rpm;
		drill_update = false;
	}
	if (drill_rot_update){
		status.actuator_id[2] = RosCanConstants::VescIds::sampler_drill_rotor;
		status.positions[2] = 0.0;
		status.velocities[2] = drill_rpm;
		status.rotor_effort = drill_current;
		drill_rot_update = false;
	}
	if (container_update){
		status.actuator_id[3] = RosCanConstants::VescIds::sampler_container;
		status.positions[3] = container_pos;
		status.velocities[3] = container_rpm;
		container_update= false;
	}
	if (vacuum_update){
		status.actuator_id[4] = RosCanConstants::VescIds::sampler_vacuum;
		status.positions[4] = 0.0;
		status.velocities[4] = vacuum_rpm;
		vacuum_update = false;
	}
	if (brush_update){
		status.actuator_id[5] = RosCanConstants::VescIds::sampler_vacuum_brush;
		status.positions[5] = 0.0;
		status.velocities[5] = brush_rpm;
		brush_update = false;
	}
	if (clamp_update){
		status.actuator_id[6] = RosCanConstants::VescIds::sampler_clamp;
		status.positions[6] = clamp_pos;
		status.velocities[6] = 0.0;
		clamp_update = false;
	}
	// status.weight_a = mStatus8.weightA;
	// status.weight_b = mStatus8.weightB;
	// status.weight_c = mStatus8.weightC;
	// status.ph = mStatus8.ph;
	// status.distance = mStatus8.distance;

	// status.header.stamp = this->now();

	mSamplerCanStatusPublisher->publish(status);

	if (mStatus8Fresh)
		mStatus8Fresh = false;
}

RCLCPP_COMPONENTS_REGISTER_NODE(SamplerStatusForwarder)
