#include <can_bridge/SamplerControl.hpp>

SamplerControl::SamplerControl(const rclcpp::NodeOptions & options) : Node("sampler_control", options)
{
	const rclcpp::QoS qos = rclcpp::QoS(rclcpp::KeepLast(256));

    mLastRoverStatus = std::make_shared<const RoverStatusMsg>();
    mLastBatteryInfo = std::make_shared<const BatteryInfoMsg>();

    mRawCanPub = this->create_publisher<CanFrame>(RosCanConstants::RosTopics::can_raw_TX, qos);

    mSamplerCmdSub = this->create_subscription<SamplerCmdMsg>(
            RosCanConstants::RosTopics::can_sampler_cmd, qos,
		    std::bind(&SamplerControl::handleSamplerCmd, this, std::placeholders::_1));

    mRoverStatusSub = this->create_subscription<RoverStatusMsg>(
		    RosCanConstants::RosTopics::mqtt_rover_status, qos,
		    std::bind(&SamplerControl::handleRoverStatus, this, std::placeholders::_1));

    mBatteryInfoSub = this->create_subscription<BatteryInfoMsg>(
            RosCanConstants::RosTopics::can_battery_info, qos,
            std::bind(&SamplerControl::handleBatteryInfo, this, std::placeholders::_1));

    mTimer = this->create_timer(std::chrono::milliseconds(50), std::bind(&SamplerControl::handleTimerClb, this));

	stopSampler();
}

void SamplerControl::handleSamplerCmd(const SamplerCmdMsg::ConstSharedPtr &samplerCmd)
{
    if (isSamplerMode(mLastRoverStatus))
        mLastSamplerCmd = samplerCmd;
    else
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5 * 60 * 1000, // Throttle duration (5 minutes)
                             "When non-sampler mode is selected, incoming SamplerCmds messages are discarded.");
}

void SamplerControl::handleRoverStatus(const RoverStatusMsg::ConstSharedPtr &roverStatusMsg)
{
    bool was_sampler_mode = isSamplerMode(mLastRoverStatus);
    bool current_sampler_mode = isSamplerMode(roverStatusMsg);

   
    if (was_sampler_mode && !current_sampler_mode)
    {
        stopSampler();
    }
    
    else if (!was_sampler_mode && current_sampler_mode)
    {
        sampler_in_stop = false;
    }

    mLastRoverStatus = roverStatusMsg;
}

void SamplerControl::handleBatteryInfo(const BatteryInfoMsg::ConstSharedPtr &msg)
{
    mLastBatteryInfo = msg;
}

bool SamplerControl::isSamplerMode(const RoverStatusMsg::ConstSharedPtr &msg)
{
    // Black Mushroom
    if (mLastBatteryInfo->hotswap_status & BatteryInfoMsg::DRIVE_STOP)
    {
        return false;
    }

    int32_t mode = msg->control_mode;

    if (msg->communication_state != RoverStatusMsg::COMMUNICATION_STATE_OPENED)
    {
        return false;
    }

    // NONE, ESTOP
    if (mode == RoverStatusMsg::CONTROL_MODE_NONE ||
        (mode & RoverStatusMsg::CONTROL_MODE_ESTOP))
    {
        if (mode == 0)
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1 * 60 * 1000, // Throttle duration (1 minute)
                                  "CONTROL_MODE is NONE! Treating as ESTOP.");

        return false;
    }

    // DEEP_SAMPLER, SURFACE_SAMPLER, DEEP_SAMPLER_AUTONOMY, SURFACE_SAMPLER_AUTONOMY
    return mode & (SAMPLER_MODE_MASK);
}

void SamplerControl::stopSampler()
{	


	VESC_CommandFrame vesc_container[8];
	vesc_container[0].vescID = RosCanConstants::VescIds::sampler_platform;
	vesc_container[0].command = VESC_COMMAND_SET_DUTY;
	vesc_container[0].commandData = 0.0;

	vesc_container[1].vescID = RosCanConstants::VescIds::sampler_drill;
	vesc_container[1].command = VESC_COMMAND_SET_DUTY;
	vesc_container[1].commandData = 0.0;

	vesc_container[2].vescID = RosCanConstants::VescIds::sampler_drill_rotor;
	vesc_container[2].command = VESC_COMMAND_SET_DUTY;
	vesc_container[2].commandData = 0.0;

	vesc_container[3].vescID = RosCanConstants::VescIds::sampler_container;
	vesc_container[3].command = VESC_COMMAND_SET_DUTY;
	vesc_container[3].commandData = 0.0;

	vesc_container[4].vescID = RosCanConstants::VescIds::sampler_vacuum;
	vesc_container[4].command = VESC_COMMAND_SET_DUTY;
	vesc_container[4].commandData = 0.0;

	vesc_container[5].vescID = RosCanConstants::VescIds::sampler_vacuum_brush;
	vesc_container[5].command = VESC_COMMAND_SET_DUTY;
	vesc_container[5].commandData = 0.0;

	vesc_container[6].vescID = RosCanConstants::VescIds::sampler_clamp;
	vesc_container[6].command = VESC_COMMAND_SET_DUTY;
	vesc_container[6].commandData = 0.0;
	
	

	// vesc_container[7].vescID = RosCanConstants::VescIds::sampler_vacuum_b;
	// vesc_container[7].command = VESC_COMMAND_SET_DUTY;
	// vesc_container[7].commandData = mLastSamplerCmd->vacuum_b;

	publish(vesc_container, 7);
	sampler_in_stop = true;
	mLastSamplerCmd.reset();
	// vesc_container[7].vescID = RosCanConstants::VescIds::sampler_vacuum_b;
	// vesc_container[7].command = VESC_COMMAND_SET_DUTY;
	// vesc_container[7].commandData = mLastSamplerCmd->vacuum_b;

	

	//mProbeDisableTimestamp = this->now();
}

void SamplerControl::handleTimerClb()
{
	//bool is_within_grace_period = (this->now() - mProbeDisableTimestamp < rclcpp::Duration(1, 0)); // 1 sec grace

	// if (isSamplerMode(mLastRoverStatus) || is_within_grace_period)
	// {
		
	// }

	publishSamplerData();
}

void SamplerControl::publishSamplerData()
{
	
	if (sampler_in_stop || !mLastSamplerCmd){
		return;
	}
	
	VESC_CommandFrame vesc_container[8];
	vesc_container[0].vescID = mLastSamplerCmd->actuator_id[0];
	vesc_container[0].command = mLastSamplerCmd->command_id[0];
	vesc_container[0].commandData = mLastSamplerCmd->set_value[0];

	vesc_container[1].vescID = mLastSamplerCmd->actuator_id[1];
	vesc_container[1].command = mLastSamplerCmd->command_id[1];
	vesc_container[1].commandData = mLastSamplerCmd->set_value[1];

	vesc_container[2].vescID = mLastSamplerCmd->actuator_id[2];
	vesc_container[2].command = mLastSamplerCmd->command_id[2];
	vesc_container[2].commandData = mLastSamplerCmd->set_value[2];

	vesc_container[3].vescID = mLastSamplerCmd->actuator_id[3];
	vesc_container[3].command = mLastSamplerCmd->command_id[3];
	vesc_container[3].commandData = mLastSamplerCmd->set_value[3];

	vesc_container[4].vescID = mLastSamplerCmd->actuator_id[4];
	vesc_container[4].command = mLastSamplerCmd->command_id[4];
	vesc_container[4].commandData = mLastSamplerCmd->set_value[4];

	vesc_container[5].vescID = mLastSamplerCmd->actuator_id[5];
	vesc_container[5].command = mLastSamplerCmd->command_id[5];
	vesc_container[5].commandData = mLastSamplerCmd->set_value[5];

	vesc_container[6].vescID = mLastSamplerCmd->actuator_id[6];
	vesc_container[6].command = mLastSamplerCmd->command_id[6];
	vesc_container[6].commandData = mLastSamplerCmd->set_value[6];

	// vesc_container[7].vescID = RosCanConstants::VescIds::sampler_vacuum_b;
	// vesc_container[7].command = VESC_COMMAND_SET_DUTY;
	// vesc_container[7].commandData = mLastSamplerCmd->vacuum_b;

	publish(vesc_container, 7);
}

void SamplerControl::publish(const VESC_CommandFrame *arr, int arr_size)
{

	VESC_RawFrame rf;
	for (int i = 0; i < arr_size; i++)
	{
		VESC_ZeroMemory(&rf, sizeof(VESC_RawFrame));
		VESC_convertCmdToRaw(&rf, &arr[i]);
		mRawCanPub->publish(VescInterop::vescToRos(rf));
	}
}

RCLCPP_COMPONENTS_REGISTER_NODE(SamplerControl)
