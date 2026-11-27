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
	// RCLCPP_INFO(
	// 	this->get_logger(),
	// 	"Received CAN frame: ID=0x%X, VESC ID=0x%X",
	// 	frame->id,
	// 	rf.vescID
	// );

	VESC_Status_1 status1;
	VESC_Status_7 status7;
	if((rf.vescID < 0x80 || rf.vescID > 0x87)){
		return;
	}
	RCLCPP_INFO(this->get_logger(), 
                             "Should check each joint ID");

	switch (rf.vescID)
	{
	case 0x80:												//RosCanConstants::VescIds::sampler_platform
		VESC_ZeroMemory(&status1, sizeof(status1));
		VESC_ZeroMemory(&status7, sizeof(status7));
	 	if (VESC_convertRawToStatus1(&status1, &rf)) {
			platform_rpm = status1.erpm;
			platform_update = true;
			RCLCPP_INFO(this->get_logger(), "Platform Status 1 decoded: RPM=%f", platform_rpm);
		}
		else if (VESC_convertRawToStatus7(&status7, &rf)) {
			platform_pos = status7.precisePos;
			platform_update = true;
			RCLCPP_INFO(this->get_logger(), "Platform Status 7 decoded: position=%f", platform_pos);
		}
	break;
	case 0x81:												//RosCanConstants::VescIds::sampler_drill
		VESC_ZeroMemory(&status1, sizeof(status1));
		VESC_ZeroMemory(&status7, sizeof(status7));
	 	if(VESC_convertRawToStatus1(&status1, &rf)){
			drill_rpm = status1.erpm;
			drill_update = true;
		}
		else if(VESC_convertRawToStatus7(&status7, &rf)){
			drill_pos = status7.precisePos;
			drill_update = true;
			
		}
	break;
	case 0x82:												//RosCanConstants::VescIds::sampler_drill_rotor
		VESC_ZeroMemory(&status1, sizeof(status1));
		VESC_ZeroMemory(&status7, sizeof(status7));
	 	if(VESC_convertRawToStatus1(&status1, &rf)){
			drill_rot_rpm = status1.erpm;
			drill_current = status1.current;
			drill_rot_update = true;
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
		
		}
		else if(VESC_convertRawToStatus7(&status7, &rf)){
			container_pos = status7.precisePos;
			container_update = true;
			
		}
	break;
	case 0x85:												//RosCanConstants::VescIds::sampler_vacuum
		VESC_ZeroMemory(&status1, sizeof(status1));
	 	if(VESC_convertRawToStatus1(&status1, &rf)){
			vacuum_rpm = status1.erpm;
			vacuum_update = true;
			
		}
	break;
	case 0x86:												//RosCanConstants::VescIds::sampler_vacuum_brush
		VESC_ZeroMemory(&status1, sizeof(status1));
	 	if(VESC_convertRawToStatus1(&status1, &rf)){
			brush_rpm = status1.erpm;
			brush_update = true;
			
		}
	break;
	case 0x87:												//RosCanConstants::VescIds::sampler_clamp
		VESC_ZeroMemory(&status7, sizeof(status7));
	 	if(VESC_convertRawToStatus7(&status7, &rf)){
			clamp_pos = status7.precisePos;
			clamp_update = true;
			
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
    rex_interfaces::msg::SamplerCanStatus status;

    if (platform_update)
    {
        status.actuator_id.push_back(RosCanConstants::VescIds::sampler_platform);
        status.positions.push_back(platform_pos);
        status.velocities.push_back(platform_rpm);
        platform_update = false;
    }

    if (drill_update)
    {
        status.actuator_id.push_back(RosCanConstants::VescIds::sampler_drill);
        status.positions.push_back(drill_pos);
        status.velocities.push_back(drill_rpm);
        drill_update = false;
    }

    if (drill_rot_update)
    {
        status.actuator_id.push_back(RosCanConstants::VescIds::sampler_drill_rotor);
        status.positions.push_back(0.0);
        status.velocities.push_back(drill_rpm);
        status.rotor_effort = drill_current;
        drill_rot_update = false;
    }

    if (container_update)
    {
        status.actuator_id.push_back(RosCanConstants::VescIds::sampler_container);
        status.positions.push_back(container_pos);
        status.velocities.push_back(container_rpm);
        container_update = false;
    }

    if (vacuum_update)
    {
        status.actuator_id.push_back(RosCanConstants::VescIds::sampler_vacuum);
        status.positions.push_back(0.0);
        status.velocities.push_back(vacuum_rpm);
        vacuum_update = false;
    }

    if (brush_update)
    {
        status.actuator_id.push_back(RosCanConstants::VescIds::sampler_vacuum_brush);
        status.positions.push_back(0.0);
        status.velocities.push_back(brush_rpm);
        brush_update = false;
    }

    if (clamp_update)
    {
        status.actuator_id.push_back(RosCanConstants::VescIds::sampler_clamp);
        status.positions.push_back(clamp_pos);
        status.velocities.push_back(0.0);
        clamp_update = false;
    }

    // Don't publish an empty message.
    if (status.actuator_id.empty())
        return;

    mSamplerCanStatusPublisher->publish(status);
}

RCLCPP_COMPONENTS_REGISTER_NODE(SamplerStatusForwarder)
