#include "berxel_camera_ros2_driver.h"
#include "aligned_rgbd_publisher.h"
#include <csignal>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#ifdef _WIN32
#include <Windows.h>
#else
#include <unistd.h>
#endif

namespace berxel_ros2
{


inline void signalHandler(int signum)
{
	printf(" Signal is received! Terminate Berxel Camera Node...\n");
	// destroyDevice();
	rclcpp::shutdown();
	exit(signum);
}

    
BerxelCameraDriver::BerxelCameraDriver() : 
	Node("berxel_camera_driver", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)),
	m_rosClock(RCL_ROS_TIME),
	m_bHeartbeat(false)

{
	RCLCPP_INFO(m_berxelLogger, "Berxel ROS2 v%s", BERXEL_ROS2_VERSION_STR);
	
	signal(SIGINT, signalHandler);

	m_pContext = berxel::BerxelHawkContext::getBerxelContext();
	if (m_pContext != NULL)
		m_pContext->setDeviceStateCallback(onDeviceStatusChange,this);
    //pthread_mutex_init(&m_mutex_cb, NULL);
}

BerxelCameraDriver::~BerxelCameraDriver()
{
	m_bThreadRunning = false;
	m_bStreamRunning = false;
	if (m_bDataMonitor)
		m_nThreadID.join();
	if (m_alignedRgbd) {
		m_alignedRgbd->setStreaming(false);
	}
	destroyDevice();
    //pthread_mutex_destroy(&m_mutex_cb);
	if (m_pPointClouds != NULL)
	{
		free(m_pPointClouds);
		m_pPointClouds = NULL;
	}
}

int32_t BerxelCameraDriver::init()
{
	if (m_pContext == NULL)
		return -1;
	RCLCPP_INFO(m_berxelLogger, "Berxel Camera Ros2 Node Init");
	getParameters();
	m_getImageSrv = this->create_service<plug_interface::srv::GetImage>(
		"~/get_image",
		[this](const plug_interface::srv::GetImage::Request::SharedPtr request,
			plug_interface::srv::GetImage::Response::SharedPtr response) {
			getImage(request, response);
		});

	if (m_bThreadRunning == false && m_bDataMonitor) {
		m_nThreadID = std::thread(berxelDataKeepLiveThread, this);
		// if (ret != 0) {
		// 	RCLCPP_INFO(m_berxelLogger, "Thread create failed.ret = %d", ret);
		// 	// return -1;
		// } 
		// else {
			m_bThreadRunning = true;
		// }
	}

	int32_t ret = 0;
	ret = startCamera();
	if (ret != 0)
	{
		RCLCPP_ERROR(m_berxelLogger, "start camera error");
		return ret;
	}

	if (m_bEnableStreamRecovery &&
		(m_nStreadmType & (BERXEL_HAWK_COLOR_STREAM | BERXEL_HAWK_DEPTH_STREAM)))
	{
		m_streamRecoveryTimer = create_wall_timer(
			std::chrono::milliseconds(200),
			[this]() { processStreamRecovery(); });
	}

	// m_cameraInfo[BERXEL_HAWK_COLOR_STREAM] = std::make_shared<sensor_msgs::msg::CameraInfo>();
	// m_cameraInfo[BERXEL_HAWK_DEPTH_STREAM] = std::make_shared<sensor_msgs::msg::CameraInfo>();
	// m_cameraInfo[BERXEL_HAWK_IR_STREAM] = std::make_shared<sensor_msgs::msg::CameraInfo>();

	return 0;
}

void BerxelCameraDriver::getParameters()
{
	// this->get_parameter_or("enable_depth", m_bEnableDepth, DEPTH_ENABLE);
	// this->get_parameter_or("enable_color", m_bEnableColor, COLOR_ENABLE);
	// this->get_parameter_or("enable_ir", m_bEnableIr, IR_ENABLE);

    this->get_parameter_or("enable_pointcloud", m_bEnablePointCloud, CLOUDPOINT_ENABLE);
	this->get_parameter_or("enable_align", m_bEnableRegistration, ALIGN_ENABLE);
	this->get_parameter_or("enable_denoise", m_bEnableDenoise, ENABLE_DENOISE);
	this->get_parameter_or("enable_denoise_filter", m_bEnableDenoiseFilter, ENABLE_DENOISE_FILTER);
	this->get_parameter_or("enable_device_timestamp", m_bEnableDeviceTimestamp, ENABLE_DEVICE_TIMESTAMP);
	this->get_parameter_or("enable_temperature_compensation", m_bEnableTemperatureCompensation, false);
	this->get_parameter_or("enable_ordered_pointcloud", m_bOrderedCloudPoint, true);
	this->get_parameter_or("enable_set_depth_Confidence", m_bEnableSetDepthConfidence, true);
	this->get_parameter_or("enable_depth_ae", m_bEnableDepthAE, true);
	this->get_parameter_or("enable_edge_optimization", m_bEnableEdgeOptimization, true);
	this->get_parameter_or("enable_hight_fps_mode", m_bEnableHightFpsMode, true);
	this->get_parameter_or("enable_adjust_ae_gain_range", m_bEnableAEGainRange, true);
	this->get_parameter_or("enable_data_monitor", m_bDataMonitor, false);
	this->get_parameter_or("enable_stream_recovery", m_bEnableStreamRecovery, true);
	this->get_parameter_or(
		"invalid_frames_before_restart", m_nInvalidFramesBeforeRestart, INVALID_FRAMES_BEFORE_RESTART);
	if (m_nInvalidFramesBeforeRestart < 1) {
		m_nInvalidFramesBeforeRestart = 1;
	}
	this->get_parameter_or("Optimize_X_Direction", m_bOptimizeXDirection, true);
	this->get_parameter_or("Optimize_Y_Direction", m_bOptimizeYDirection, true);
	this->get_parameter_or("Optimize_Precision", m_bOptimizePrecision, true);

	this->get_parameter_or("DeviceName", m_str_device_name, std::string(DEFAULT_DEVICE_NAME));
	this->get_parameter_or("serial_number", m_str_serial_num, std::string(""));
	this->get_parameter_or("device_port", m_str_device_port, std::string(""));
	this->get_parameter_or("device_bus", m_nDeviceBus, 0);

	this->get_parameter_or("depth_width", m_nDepthWidth, DEPTH_WIDTH);
	this->get_parameter_or("depth_height", m_nDepthHeight, DEPTH_HEIGHT);
	this->get_parameter_or("color_width", m_nColorWidth, COLOR_WIDTH);
	this->get_parameter_or("color_height", m_nColorHeight, COLOR_HEIGHT);
	this->get_parameter_or("ir_width", m_nIrWidth, IR_WIDTH);
	this->get_parameter_or("ir_height", m_nIrHeight, IR_HEIGHT);
	this->get_parameter_or("depth_fps", m_nDepthFps, DEPTH_FPS);
	this->get_parameter_or("aligned_rgbd_fps", m_alignedRgbdFps, 15.0);
	if (m_alignedRgbdFps < 1.0) {
		m_alignedRgbdFps = 1.0;
	} else if (m_alignedRgbdFps > 30.0) {
		m_alignedRgbdFps = 30.0;
	}
	this->get_parameter_or("stream_flag", m_nStreamFlag, STREAM_FLAG);
	this->get_parameter_or("stream_type", m_nStreadmType, STREAM_TYPE);
	if (m_nStreadmType == 5)
		m_nStreadmType = 0x20;

	this->get_parameter_or("depth_confidence", m_nDepthConfidence, 3);
	this->get_parameter_or("depth_current", m_nDepthElectricCurrent, 15);
	this->get_parameter_or("depth_exposure_time", m_nDepthExposureTime, 33);
	this->get_parameter_or("depth_gain", m_nDepthGain, 1);
	this->get_parameter_or("depth_ae_gain_range_min", m_nDepthAEGainRangeMin, 1);
	this->get_parameter_or("depth_ae_gain_range_max", m_nDepthAEGainRangeMax, 4);

	this->get_parameter_or("camera_link_x", m_camera_link_x, CAMERA_LINK_X);
	this->get_parameter_or("camera_link_y", m_camera_link_y, CAMERA_LINK_Y);
	this->get_parameter_or("camera_link_z", m_camera_link_z, CAMERA_LINK_Z);
	this->get_parameter_or("camera_link_roll", m_camera_link_roll, CAMERA_LINK_ROLL);
	this->get_parameter_or("camera_link_pitch", m_camera_link_pitch, CAMERA_LINK_PITCH);
	this->get_parameter_or("camera_link_yaw", m_camera_link_yaw, CAMERA_LINK_YAW);

	this->get_parameter_or("camera_rgb_frame_x", m_camera_rgb_frame_x, CAMERA_RGB_X);
	this->get_parameter_or("camera_rgb_frame_y", m_camera_rgb_frame_y, CAMERA_RGB_Y);
	this->get_parameter_or("camera_rgb_frame_z", m_camera_rgb_frame_z, CAMERA_RGB_Z);
	this->get_parameter_or("camera_rgb_frame_roll", m_camera_rgb_frame_roll, CAMERA_RGB_ROLL);
	this->get_parameter_or("camera_rgb_frame_pitch", m_camera_rgb_frame_pitch, CAMERA_RGB_PITCH);
	this->get_parameter_or("camera_rgb_frame_yaw", m_camera_rgb_frame_yaw, CAMERA_RGB_YAW);

	this->get_parameter_or("camera_depth_frame_x", m_camera_depth_frame_x, CAMERA_DEPTH_X);
	this->get_parameter_or("camera_depth_frame_y", m_camera_depth_frame_y, CAMERA_DEPTH_Y);
	this->get_parameter_or("camera_depth_frame_z", m_camera_depth_frame_z, CAMERA_DEPTH_Z);
	this->get_parameter_or("camera_depth_frame_roll", m_camera_depth_frame_roll, CAMERA_DEPTH_ROLL);
	this->get_parameter_or("camera_depth_frame_pitch", m_camera_depth_frame_pitch, CAMERA_DEPTH_PITCH);
	this->get_parameter_or("camera_depth_frame_yaw", m_camera_depth_frame_yaw, CAMERA_DEPTH_YAW);

	this->get_parameter_or("camera_rgb_optical_frame_x", m_camera_rgb_optical_frame_x, CAMERA_RGB_OPTICAL_X);
	this->get_parameter_or("camera_rgb_optical_frame_y", m_camera_rgb_optical_frame_y, CAMERA_RGB_OPTICAL_Y);
	this->get_parameter_or("camera_rgb_optical_frame_z", m_camera_rgb_optical_frame_z, CAMERA_RGB_OPTICAL_Z);
	this->get_parameter_or("camera_rgb_optical_frame_roll", m_camera_rgb_optical_frame_roll, CAMERA_RGB_OPTICAL_ROLL);
	this->get_parameter_or("camera_rgb_optical_frame_pitch", m_camera_rgb_optical_frame_pitch, CAMERA_RGB_OPTICAL_PITCH);
	this->get_parameter_or("camera_rgb_optical_frame_yaw", m_camera_rgb_optical_frame_yaw, CAMERA_RGB_OPTICAL_YAW);

	this->get_parameter_or("camera_depth_optical_frame_x", m_camera_depth_optical_frame_x, CAMERA_DEPTH_OPTICAL_X);
	this->get_parameter_or("camera_depth_optical_frame_y", m_camera_depth_optical_frame_y, CAMERA_DEPTH_OPTICAL_Y);
	this->get_parameter_or("camera_depth_optical_frame_z", m_camera_depth_optical_frame_z, CAMERA_DEPTH_OPTICAL_Z);
	this->get_parameter_or("camera_depth_optical_frame_roll", m_camera_depth_optical_frame_roll, CAMERA_DEPTH_OPTICAL_ROLL);
	this->get_parameter_or("camera_depth_optical_frame_pitch", m_camera_depth_optical_frame_pitch, CAMERA_DEPTH_OPTICAL_PITCH);
	this->get_parameter_or("camera_depth_optical_frame_yaw", m_camera_depth_optical_frame_yaw, CAMERA_DEPTH_OPTICAL_YAW);

	m_base_frame_id = m_str_device_name + "/berxel_base_link";
	m_camera_frame_id = m_str_device_name + "/berxel_camera_link";
	m_color_frame_id = m_str_device_name + "/berxel_camera_color_frame";
	m_depth_frame_id = m_str_device_name + "/berxel_camera_depth_frame";
	m_ir_frame_id = m_str_device_name + "/berxel_camera_ir_frame";
	m_color_optical_frame_id = m_str_device_name + "/berxel_camera_color_optical_frame";
	m_depth_optical_frame_id = m_str_device_name + "/berxel_camera_depth_optical_frame";
	m_ir_optical_frame_id = m_str_device_name + "/berxel_camera_ir_optical_frame";


	m_pPointClouds = (berxel::BerxelHawkPoint3D*)malloc(m_nDepthWidth * m_nDepthHeight * sizeof(berxel::BerxelHawkPoint3D));
	// this->get_parameter_or("base_frame_id", m_base_frame_id, std::string(DEFAULT_BASE_FRAME_ID));
	// this->get_parameter_or("camera_frame_id", m_camera_frame_id, std::string(DEFAULT_CAMERA_FRAME_ID));
	// this->get_parameter_or("depth_frame_id", m_depth_frame_id, std::string(DEFAULT_DEPTH_FRAME_ID));
	// this->get_parameter_or("ir_frame_id", m_ir_frame_id, std::string(DEFAULT_IR_FRAME_ID));
	// this->get_parameter_or("color_frame_id", m_color_frame_id, std::string(DEFAULT_COLOR_FRAME_ID));
	// this->get_parameter_or("depth_optical_frame_id", m_depth_optical_frame_id, std::string(DEFAULT_DEPTH_OPTICAL_FRAME_ID));
	// this->get_parameter_or("ir_optical_frame_id", m_ir_optical_frame_id, std::string(DEFAULT_IR_OPTICAL_FRAME_ID));
	// this->get_parameter_or("color_optical_frame_id", m_color_optical_frame_id, std::string(DEFAULT_COLOR_OPTICAL_FRAME_ID));
}

int32_t BerxelCameraDriver::startCamera()
{
	m_curFx  = m_curCx = 0.0f;
	RCLCPP_INFO(m_berxelLogger, "Start Berxel Device");
	berxel::BerxelHawkDeviceInfo* pDeviceInfo = NULL;
	uint32_t deviceCount = 0;
	m_pContext->getDeviceList(&pDeviceInfo, &deviceCount);
	if((deviceCount <= 0) || (NULL == pDeviceInfo))
	{
		RCLCPP_ERROR(m_berxelLogger, "Get No Connected BerxelDevice");
		return -1;
	}
	memset(&m_CurrentDeviceInfo, 0x00, sizeof(m_CurrentDeviceInfo));
	if (m_str_device_port.empty()) {
		if (m_str_serial_num.empty()) {
			m_CurrentDeviceInfo = pDeviceInfo[0];
		}
		else {
			for (int i = 0; i < deviceCount; i++) {
				if (strcmp(pDeviceInfo[i].serialNumber, m_str_serial_num.c_str()) == 0) {
					m_CurrentDeviceInfo = pDeviceInfo[i];
					break;
				}
			}
		}
	}
	else
	{
		for (int i = 0; i < deviceCount; i++) 
		{
			if (strcmp(pDeviceInfo[i].devicePort, m_str_device_port.c_str()) == 0 && (m_nDeviceBus == pDeviceInfo[i].devBus)) 
			{
				m_CurrentDeviceInfo = pDeviceInfo[i];
				break;
			}
		}
	}

	if (m_CurrentDeviceInfo.vendorId == 0x00)
	{
		RCLCPP_ERROR(m_berxelLogger, "Get Current Device Info Error !!!");
		return -1;
	}

	RCLCPP_INFO(m_berxelLogger, "Will Open Device : %s", m_CurrentDeviceInfo.serialNumber);
	m_pHawkDevice = m_pContext->openDevice(m_CurrentDeviceInfo);
	if(NULL == m_pHawkDevice)
	{       
		RCLCPP_ERROR(m_berxelLogger, "Open BerxelDevice Failed");
		return -1;
	}

	memset((uint8_t*)&m_DeviceIntrinsicParams, 0x00, sizeof(berxel::BerxelHawkDeviceIntrinsicParams));
	m_pHawkDevice->getDeviceIntriscParams(&m_DeviceIntrinsicParams);
	memcpy((uint8_t*)&m_rgbIntrinsicParams, (uint8_t*)&m_DeviceIntrinsicParams.colorIntrinsicParams, sizeof(berxel::BerxelHawkCameraIntrinsic));
	memcpy((uint8_t*)&m_irIntrinsicParams, (uint8_t*)&m_DeviceIntrinsicParams.irIntrinsicParams, sizeof(berxel::BerxelHawkCameraIntrinsic));
	memcpy((uint8_t*)&m_depthIntrinsicParams, (uint8_t*)&m_DeviceIntrinsicParams.liteIrIntrinsicParams, sizeof(berxel::BerxelHawkCameraIntrinsic));
	memcpy((uint8_t*)&m_rotaParams, (uint8_t*)&m_DeviceIntrinsicParams.rotateIntrinsicParams, sizeof(berxel::BerxelHawkCameraIntrinsic));



	m_pHawkDevice->setSystemClock();
	m_pHawkDevice->setDenoiseStatus(m_bEnableDenoise);
	m_pHawkDevice->openNoiseFilter(m_bEnableDenoiseFilter);
	m_pHawkDevice->setRegistrationEnable(m_bEnableRegistration);

	m_pHawkDevice->setTemperatureCompensationEnable(m_bEnableTemperatureCompensation);
	//set depth confidence
	if (m_bEnableSetDepthConfidence) {
		int ret = m_pHawkDevice->setDepthConfidence(m_nDepthConfidence);
		RCLCPP_INFO(m_berxelLogger, "Set Depth Confidence : %d, ret : %d", m_nDepthConfidence, ret);
	}

	//set depth current
	m_pHawkDevice->setDepthElectricCurrent(m_nDepthElectricCurrent * 100);

	//set depth auto exposure status
	uint32_t depthAeStatus = 0;
	m_pHawkDevice->getDepthAEStatus(&depthAeStatus);
	bool enable_ae = depthAeStatus ? true : false;
	if (enable_ae != m_bEnableDepthAE)
	{
		RCLCPP_INFO(m_berxelLogger, "Set AE Status : %d", m_bEnableDepthAE);
		m_pHawkDevice->setDepthAEStatus(m_bEnableDepthAE);
	}

	if (m_bEnableDepthAE == false)
	{
		m_pHawkDevice->setDepthExposure(m_nDepthExposureTime);
		m_pHawkDevice->setDepthGain(m_nDepthGain);
	}

	//set edge optimization status
	m_pHawkDevice->setEdgeOptimizationStatus(m_bEnableEdgeOptimization);

	//set hight fps mode
	m_pHawkDevice->enableHightFpsMode(m_bEnableHightFpsMode);

	if (m_bEnableAEGainRange && m_bEnableDepthAE)
	{
		m_pHawkDevice->setDepthAEGainRange(m_nDepthAEGainRangeMin, m_nDepthAEGainRangeMax);
	}

	m_pHawkDevice->setDepthOptimizationStatus(m_bOptimizeXDirection, m_bOptimizeYDirection, m_bOptimizePrecision);

	RCLCPP_INFO(m_berxelLogger, "m_nStreamFlag : %d, m_nStreadmType : 0x%x", m_nStreamFlag, m_nStreadmType);
	m_pHawkDevice->setStreamFlagMode((berxel::BerxelHawkStreamFlagMode)m_nStreamFlag);

	auto applyDeviceFrameMode = [&](berxel::BerxelHawkStreamType streamType, int &width, int &height) {
		berxel::BerxelHawkStreamFrameMode frameMode;
		m_pHawkDevice->getCurrentFrameMode(streamType, &frameMode);
		// Singular mode keeps yaml resolution; Mix VGA/HD/QVGA use SDK defaults
		// (same pattern as camera_test/berxel_camera_adapter.py).
		if (m_nStreamFlag == 1) {
			frameMode.resolutionX = width;
			frameMode.resolutionY = height;
		}
		if (m_nDepthFps > 0) {
			frameMode.framerate = m_nDepthFps;
		}
		int32_t ret = m_pHawkDevice->setFrameMode(streamType, &frameMode);
		if (ret != 0) {
			RCLCPP_WARN(
				m_berxelLogger,
				"setFrameMode stream 0x%x failed ret=%d, using mode %dx%d@%dfps",
				streamType, ret, frameMode.resolutionX, frameMode.resolutionY, frameMode.framerate);
		}
		width = frameMode.resolutionX;
		height = frameMode.resolutionY;
	};

	if (m_nStreadmType & BERXEL_HAWK_COLOR_STREAM) {
		applyDeviceFrameMode(berxel::BERXEL_HAWK_COLOR_STREAM, m_nColorWidth, m_nColorHeight);
	}
	if (m_nStreadmType & BERXEL_HAWK_DEPTH_STREAM) {
		applyDeviceFrameMode(berxel::BERXEL_HAWK_DEPTH_STREAM, m_nDepthWidth, m_nDepthHeight);
	}
	if (m_nStreadmType & BERXEL_HAWK_LIGHT_IR_STREAM) {
		applyDeviceFrameMode(berxel::BERXEL_HAWK_LIGHT_IR_STREAM, m_nIrWidth, m_nIrHeight);
	}

	RCLCPP_INFO(
		m_berxelLogger,
		"Active frame mode color=%dx%d depth=%dx%d fps=%d",
		m_nColorWidth, m_nColorHeight, m_nDepthWidth, m_nDepthHeight, m_nDepthFps);

	if (m_pPointClouds != nullptr) {
		free(m_pPointClouds);
	}
	m_pPointClouds = (berxel::BerxelHawkPoint3D*)malloc(
		m_nDepthWidth * m_nDepthHeight * sizeof(berxel::BerxelHawkPoint3D));

	initCameraIntrinsic();
	updateCameraInfo(BERXEL_HAWK_COLOR_STREAM);
	updateCameraInfo(BERXEL_HAWK_DEPTH_STREAM);
	updateCameraInfo(BERXEL_HAWK_IR_STREAM);

	createPublishers();

    int ret = m_pHawkDevice->startStreams(m_nStreadmType, onNewFrameCallback, this);
	if(ret != 0)
	{
		RCLCPP_ERROR(m_berxelLogger, "Open Berxel Stream Failed");
		return -1;
	}
	m_bStreamRunning = true;

	if (m_bThreadRunning == false && m_bDataMonitor) {
		m_nThreadID = std::thread(berxelDataKeepLiveThread, this);
		// if (ret != 0) {
		// 	RCLCPP_INFO(m_berxelLogger, "thread create failed.ret = %d", ret);
		// 	return -1;
		// }

		m_bThreadRunning = true;
	}
	return 0;
}

void BerxelCameraDriver::createPublishers()
{
	// rmw_qos_profile_t custom_qos_profile = rmw_qos_profile_sensor_data;
	//m_imgDepthPublish = image_transport::create_camera_publisher(this, "camera/depth/depth_raw");
	
	if (m_nStreadmType & berxel::BERXEL_HAWK_DEPTH_STREAM) {
		m_imgDepthPublish = image_transport::create_publisher(this, "depth/depth_raw");
		m_pDepthInfoPublish = this->create_publisher<sensor_msgs::msg::CameraInfo>("depth/camera_info", 1);
		if (m_bEnablePointCloud)
			m_pCloudPointPublish = this->create_publisher<sensor_msgs::msg::PointCloud2>("berxel_cloudpoint", 1);
	}

	if (m_nStreadmType & berxel::BERXEL_HAWK_COLOR_STREAM) {
		//m_imgColorPublish = image_transport::create_camera_publisher(this, "camera/color/color_raw", custom_qos_profile);
		m_imgColorPublish = image_transport::create_publisher(this, "color/color_raw");
		m_pColorInfoPublish = this->create_publisher<sensor_msgs::msg::CameraInfo>("color/camera_info", 1);
	}


	if (m_nStreadmType & berxel::BERXEL_HAWK_IR_STREAM || m_nStreadmType & berxel::BERXEL_HAWK_LIGHT_IR_STREAM) {
		//m_imgIrPublish = image_transport::create_camera_publisher(this, "camera/ir/ir_raw", custom_qos_profile);
		m_imgIrPublish = image_transport::create_publisher(this, "ir/ir_raw");
		m_pIrInfoPublish = this->create_publisher<sensor_msgs::msg::CameraInfo>("ir/camera_info", 1);
	}

	m_static_tf_broadcaster = std::make_shared<tf2_ros::StaticTransformBroadcaster>(shared_from_this());

	const bool color_on = (m_nStreadmType & berxel::BERXEL_HAWK_COLOR_STREAM) != 0;
	const bool depth_on = (m_nStreadmType & berxel::BERXEL_HAWK_DEPTH_STREAM) != 0;
	if (color_on && depth_on) {
		if (!m_alignedRgbd) {
			m_alignedRgbd = std::make_unique<AlignedRgbdPublisher>(
				this, m_berxelLogger, m_alignedRgbdFps, m_bEnableRegistration);
		}
		m_alignedRgbd->setStreaming(true);
	}
}

void BerxelCameraDriver::destroyDevice()
{
	if(m_pHawkDevice)
	{
		RCLCPP_INFO(m_berxelLogger, "stop stream!!!");
		m_pHawkDevice->stopStreams(m_nStreadmType);
	}

	if(m_pContext)
	{
		RCLCPP_INFO(m_berxelLogger, "close device!!!");
		m_pContext->closeDevice(m_pHawkDevice);
        berxel::BerxelHawkContext::destroyBerxelContext(m_pContext);
		m_pContext = NULL;
		m_pHawkDevice = NULL;
	}
}

#ifdef _WIN32
void _stdcall BerxelCameraDriver::onNewFrameCallback(BerxelHawkStreamType streamType, BerxelHawkFrame* pFrame, void* pUserData)
#else
void __attribute__((__stdcall__)) BerxelCameraDriver::onNewFrameCallback(berxel::BerxelHawkStreamType streamType, berxel::BerxelHawkFrame* pFrame, void* pUserData)
#endif
{
	if (NULL != pUserData)
	{
		BerxelCameraDriver* pBerxelCamera = static_cast<BerxelCameraDriver*>(pUserData);
		if(NULL != pBerxelCamera) 
		{
			pBerxelCamera->berxelFrameCallback(streamType, pFrame);
		}
	}
}

void BerxelCameraDriver::berxelFrameCallback(berxel::BerxelHawkStreamType streamType, berxel::BerxelHawkFrame* pFrame)
{
	if (m_bStreamRestartInProgress.load()) {
		if (m_pHawkDevice) {
			m_pHawkDevice->releaseFrame(pFrame);
		}
		return;
	}

	// pthread_mutex_lock(&m_mutex_cb);
	switch (streamType)
	{
	case berxel::BERXEL_HAWK_COLOR_STREAM:
		{
			berxelColorFrameCallback(pFrame);
		}
		break;
	case berxel::BERXEL_HAWK_DEPTH_STREAM:
		{
			m_bHeartbeat = true;
			berxelDepthFrameCallback(pFrame);
		}
		break;
	case berxel::BERXEL_HAWK_IR_STREAM:
	case berxel::BERXEL_HAWK_LIGHT_IR_STREAM:
		{
			berxelIrFrameCallback(pFrame);
		}
		break;
	default:
		break;
	}

	if (m_pHawkDevice)
		m_pHawkDevice->releaseFrame(pFrame);
	berxelPublishTF();

	// pthread_mutex_unlock(&m_mutex_cb);
}

#ifdef _WIN32
void _stdcall BerxelCameraDriver::onDeviceStatusChange(const char* deviceUri, const char* deviceSerialNumber, BerxelHawkDeviceStatus deviceState, void* pUserData)
#else
void __attribute__((__stdcall__)) BerxelCameraDriver::onDeviceStatusChange(const char* deviceUri, const char* deviceSerialNumber, berxel::BerxelHawkDeviceStatus deviceState, void* pUserData)
#endif
{
	if(NULL != pUserData)
	{
		BerxelCameraDriver* pBerxelCamera = static_cast<BerxelCameraDriver*>(pUserData);
		if(NULL != pBerxelCamera) 
		{
			pBerxelCamera->processDeviceStatusChange(deviceUri, deviceSerialNumber, deviceState);
		}
	}
}

int32_t BerxelCameraDriver::processDeviceStatusChange(const char* deviceUri, const char* deviceSerialNumber, berxel::BerxelHawkDeviceStatus deviceState)
{
	switch(deviceState) 
	{
    case berxel::BERXEL_HAWK_DEVICE_DISCONNECT:
		{
			RCLCPP_INFO(m_berxelLogger, "Device %s Disconnected", deviceSerialNumber);
			if (strcmp(m_CurrentDeviceInfo.deviceAddress, deviceUri) == 0 && m_pHawkDevice != NULL)
			{
				m_bStreamRunning = false;
				if (m_alignedRgbd) {
					m_alignedRgbd->setStreaming(false);
				}
				std::lock_guard<std::mutex> locker(m_mutex);
				m_pHawkDevice->stopStreams(m_nStreadmType);
#ifdef _WIN32
				Sleep(100);
#else
				usleep(100000);
#endif
				m_pContext->closeDevice(m_pHawkDevice);
				m_pHawkDevice = NULL;
			}
		}
		break;
	case berxel::BERXEL_HAWK_DEVICE_CONNECT:
		{
			RCLCPP_INFO(m_berxelLogger, "Device %s Connected", deviceSerialNumber);
			if (strcmp(m_CurrentDeviceInfo.serialNumber, deviceSerialNumber) == 0)
			{
				std::lock_guard<std::mutex> locker(m_mutex);
				startCamera();
			}
			
		}
		break;
	default:
		break;
	}

	return 0;
}

rclcpp::Time BerxelCameraDriver::timesamp2rostime(uint64_t timesamp){
	auto time = timesamp * 1000;
    return rclcpp::Time(time);

}


void BerxelCameraDriver::convertDepthToPointCloud(BerxelHawkFrame* pFrame ,BerxelHawkPoint3D* pPointClouds)
{
    int32_t index = 0;
	int yStep = 0;
	int xStep = 0;

	if (m_nDepthWidth == 284) {
		yStep = 12;
		xStep = 25;
	}
	else if (m_nDepthWidth == 568) {
		yStep = 25;
		xStep = 50;
	}
	else if (m_nDepthWidth == 1136) {
		yStep = 50;
		xStep = 100;
	}

	if ( !((fabs(m_curFx - m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].fxParam) <= 1e-6) && (fabs(m_curCx - m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].cxParam) <= 1e-6))) {

		m_curFx = m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].fxParam;
		m_curCx = m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].cxParam;

		RCLCPP_INFO(m_berxelLogger, "init fxfy array!");

		for (int i = 0; i < 1280; i++) {
			m_fxcxArray[i] = ((float)((i + xStep) - m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].cxParam)) / m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].fxParam;
		}

		for (int j = 0; j < 1280; j++) {
			m_fycyArray[j] = ((float)((j + yStep) - m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].cyParam)) / m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].fyParam;
		}

	}


    uint16_t* pData = (uint16_t*)pFrame->getData();
	float tmpDepthValue = 0;
    for(int j = 0; j < m_nDepthHeight; ++j) {
        for(int i = 0; i < m_nDepthWidth; ++ i) {
            index = j * m_nDepthWidth + i;
			if (pFrame->getPixelType() == berxel::BERXEL_HAWK_PIXEL_TYPE_DEP_16BIT_12I_4D) {
				tmpDepthValue = (pData[index] * 1.0) / 16000.0;
				if (tmpDepthValue >= 4.095)
					tmpDepthValue = 0.f;
			} else {
				tmpDepthValue = (pData[index] * 1.0) / 8000.0;
				if (tmpDepthValue >= 8.191)
					tmpDepthValue = 0.f;
			}

			if(tmpDepthValue > 0) {
				pPointClouds[index].z = tmpDepthValue;
				pPointClouds[index].x = m_fxcxArray[i] * pPointClouds[index].z;
				pPointClouds[index].y = m_fycyArray[j] * pPointClouds[index].z;

			}
			else {
				pPointClouds[index].z = pPointClouds[index].x = pPointClouds[index].y = 0.0f;
			}
		}
	}
}

bool BerxelCameraDriver::isStreamFramePayloadValid(
	BerxelHawkFrame* pFrame, BerxelHawkStreamType streamType)
{
	if (pFrame == NULL) {
		return false;
	}
	const uint32_t width = pFrame->getWidth();
	const uint32_t height = pFrame->getHeight();
	if (width == 0 || height == 0) {
		return false;
	}
	uint32_t bytes_per_pixel = 0;
	switch (streamType) {
	case berxel::BERXEL_HAWK_COLOR_STREAM:
		bytes_per_pixel = 3;
		break;
	case berxel::BERXEL_HAWK_DEPTH_STREAM:
		bytes_per_pixel = 2;
		break;
	default:
		return false;
	}
	const uint32_t expected_size = width * height * bytes_per_pixel;
	return pFrame->getDataSize() == expected_size;
}

void BerxelCameraDriver::trackStreamFrameValidity(
	BerxelHawkStreamType streamType, BerxelHawkFrame* pFrame)
{
	if (!m_bEnableStreamRecovery || pFrame == NULL) {
		return;
	}

	std::atomic_uint32_t* invalid_counter = NULL;
	const char* stream_name = NULL;
	if (streamType == berxel::BERXEL_HAWK_COLOR_STREAM &&
		(m_nStreadmType & BERXEL_HAWK_COLOR_STREAM))
	{
		invalid_counter = &m_nConsecutiveInvalidColorFrames;
		stream_name = "color";
	} else if (streamType == berxel::BERXEL_HAWK_DEPTH_STREAM &&
		(m_nStreadmType & BERXEL_HAWK_DEPTH_STREAM))
	{
		invalid_counter = &m_nConsecutiveInvalidDepthFrames;
		stream_name = "depth";
	} else {
		return;
	}

	if (isStreamFramePayloadValid(pFrame, streamType)) {
		*invalid_counter = 0;
		return;
	}

	const uint32_t invalid_count = ++(*invalid_counter);
	if (invalid_count >= static_cast<uint32_t>(m_nInvalidFramesBeforeRestart) &&
		!m_bStreamRestartInProgress.load())
	{
		RCLCPP_WARN(
			m_berxelLogger,
			"%s frame payload invalid for %u consecutive frames (width=%u height=%u data_size=%u); "
			"requesting stream restart",
			stream_name, invalid_count, pFrame->getWidth(), pFrame->getHeight(), pFrame->getDataSize());
		m_bStreamRestartRequested = true;
	}
}

int32_t BerxelCameraDriver::restartCameraStreamsLocked()
{
	if (m_pHawkDevice == NULL) {
		return -1;
	}

	m_bStreamRunning = false;
	RCLCPP_WARN(m_berxelLogger, "Restarting Berxel camera streams (stop/close/start)...");

	m_pHawkDevice->stopStreams(m_nStreadmType);
#ifdef _WIN32
	Sleep(500);
#else
	usleep(500000);
#endif
	m_pContext->closeDevice(m_pHawkDevice);
	m_pHawkDevice = NULL;

	m_nConsecutiveInvalidColorFrames = 0;
	m_nConsecutiveInvalidDepthFrames = 0;
	m_bColorPublishTimeInitialized = false;
	m_bDepthPublishTimeInitialized = false;
	m_bHeartbeat = false;

	return startCamera();
}

void BerxelCameraDriver::processStreamRecovery()
{
	if (!m_bEnableStreamRecovery ||
		!(m_nStreadmType & (BERXEL_HAWK_COLOR_STREAM | BERXEL_HAWK_DEPTH_STREAM)))
	{
		return;
	}
	if (!m_bStreamRestartRequested.exchange(false)) {
		return;
	}
	if (m_bStreamRestartInProgress.exchange(true)) {
		m_bStreamRestartRequested = true;
		return;
	}

	const rclcpp::Time now = this->get_clock()->now();
	if (m_bStreamRestartTimeInitialized) {
		const double since_last_sec = (now - m_lastStreamRestartTime).seconds();
		if (since_last_sec < kMinStreamRestartIntervalSec) {
			m_bStreamRestartInProgress = false;
			m_bStreamRestartRequested = true;
			return;
		}
	}

	int32_t ret = -1;
	{
		std::lock_guard<std::mutex> locker(m_mutex);
		ret = restartCameraStreamsLocked();
	}

	m_lastStreamRestartTime = now;
	m_bStreamRestartTimeInitialized = true;
	m_bStreamRestartInProgress = false;

	if (ret != 0) {
		RCLCPP_ERROR(m_berxelLogger, "Stream recovery restart failed (ret=%d)", ret);
	} else {
		RCLCPP_INFO(m_berxelLogger, "Stream recovery restart succeeded");
	}
}

void BerxelCameraDriver::berxelColorFrameCallback(berxel::BerxelHawkFrame* pFrame)
{
	if (pFrame == NULL)
		return;

	trackStreamFrameValidity(berxel::BERXEL_HAWK_COLOR_STREAM, pFrame);

	auto color_image = std::make_shared<sensor_msgs::msg::Image>();
	color_image->header.frame_id = m_color_frame_id;
	if (m_bEnableDeviceTimestamp) {
		color_image->header.stamp = timesamp2rostime(pFrame->getTimeStamp());
	}
	else {
		color_image->header.stamp = this->get_clock()->now();
	}
	
	color_image->height = pFrame->getHeight();
	color_image->width = pFrame->getWidth();
	color_image->encoding = "rgb8";

	color_image->is_bigendian = false;
	color_image->step = sizeof(unsigned char) * 3 * color_image->width;
	color_image->data.resize(pFrame->getDataSize());

	memcpy(reinterpret_cast<char *>(&color_image->data[0]), pFrame->getData(), pFrame->getDataSize());
	m_cameraInfo[BERXEL_HAWK_COLOR_STREAM].width  = color_image->width;
	m_cameraInfo[BERXEL_HAWK_COLOR_STREAM].height = color_image->height;
	m_cameraInfo[BERXEL_HAWK_COLOR_STREAM].header.frame_id = m_color_frame_id;
	m_cameraInfo[BERXEL_HAWK_COLOR_STREAM].header.stamp = color_image->header.stamp;
	//m_imgColorPublish.publish(color_image, m_cameraInfo[BERXEL_HAWK_COLOR_STREAM]);
	m_pColorInfoPublish->publish(m_cameraInfo[BERXEL_HAWK_COLOR_STREAM]);
	{
		std::lock_guard<std::mutex> lock(m_latestImagesMutex);
		m_latestColorImage = color_image;
	}
	m_latestImagesCv.notify_all();
	m_imgColorPublish.publish(color_image);

	const rclcpp::Time now = this->get_clock()->now();
	if (m_bColorPublishTimeInitialized)
	{
		const double elapsed_ms = (now - m_lastColorPublishTime).seconds() * 1000.0;
		if (elapsed_ms > kPublishIntervalWarnMs)
		{
			RCLCPP_WARN(m_berxelLogger, "Color image publish interval too long: %.1f ms (> %.0f ms)",
				elapsed_ms, kPublishIntervalWarnMs);
		}
	}
	m_lastColorPublishTime = now;
	m_bColorPublishTimeInitialized = true;
	if (m_alignedRgbd) {
		m_alignedRgbd->onColor(color_image, m_cameraInfo[BERXEL_HAWK_COLOR_STREAM]);
	}
}

void BerxelCameraDriver::getImage(
	const plug_interface::srv::GetImage::Request::SharedPtr request,
	plug_interface::srv::GetImage::Response::SharedPtr response)
{
	constexpr auto kWaitTimeout = std::chrono::milliseconds(500);

	RCLCPP_INFO(m_berxelLogger, "get_image request: id='%s' rgb=%d depth=%d",
		request->id.c_str(), request->rgb ? 1 : 0, request->depth ? 1 : 0);

	// 判断当前帧是否足够新（300 ms 内）
	const auto is_recent = [this](const sensor_msgs::msg::Image::SharedPtr& image) {
		if (!image)
			return false;
		const auto age = this->get_clock()->now() - rclcpp::Time(image->header.stamp);
		return age.nanoseconds() >= 0 && age.nanoseconds() <= 300000000;
	};

	// 需要等待的条件：所请求的流尚无最新帧
	const auto need_wait = [&]() {
		if (request->rgb && !is_recent(m_latestColorImage))
			return true;
		if (request->depth && !is_recent(m_latestDepthImage))
			return true;
		return false;
	};

	sensor_msgs::msg::Image::SharedPtr color_image;
	sensor_msgs::msg::Image::SharedPtr depth_image;
	{
		std::unique_lock<std::mutex> lock(m_latestImagesMutex);
		if (need_wait())
		{
			RCLCPP_INFO(m_berxelLogger, "get_image: waiting up to 500 ms for fresh frame...");
			m_latestImagesCv.wait_for(lock, kWaitTimeout, [&]() { return !need_wait(); });
		}
		color_image = m_latestColorImage;
		depth_image = m_latestDepthImage;
	}

	bool color_ok = false;
	bool depth_ok = false;

	try
	{
		if (request->rgb)
		{
			if (is_recent(color_image))
			{
				cv::Mat rgb(color_image->height, color_image->width, CV_8UC3,
					color_image->data.data(), color_image->step);
				cv::Mat bgr;
				cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
				response->image_color.header = color_image->header;
				response->image_color.format = "jpeg";
				cv::imencode(".jpg", bgr, response->image_color.data);
				color_ok = true;
				RCLCPP_INFO(m_berxelLogger, "get_image: color OK (%ux%u, %zu bytes jpeg)",
					color_image->width, color_image->height, response->image_color.data.size());
			}
			else
			{
				RCLCPP_WARN(m_berxelLogger, "get_image: color timeout, no recent frame (image=%s)",
					color_image ? "stale" : "null");
			}
		}

		if (request->depth)
		{
			if (is_recent(depth_image))
			{
				cv::Mat depth(depth_image->height, depth_image->width, CV_16UC1,
					depth_image->data.data(), depth_image->step);
				response->image_depth.header = depth_image->header;
				response->image_depth.format = "png";
				cv::imencode(".png", depth, response->image_depth.data);
				depth_ok = true;
				RCLCPP_INFO(m_berxelLogger, "get_image: depth OK (%ux%u, %zu bytes png)",
					depth_image->width, depth_image->height, response->image_depth.data.size());
			}
			else
			{
				RCLCPP_WARN(m_berxelLogger, "get_image: depth timeout, no recent frame (image=%s)",
					depth_image ? "stale" : "null");
			}
		}
	}
	catch (const cv::Exception& ex)
	{
		RCLCPP_ERROR(m_berxelLogger, "get_image: compress failed: %s", ex.what());
	}

	// 汇总结果打印
	const bool all_ok = (!request->rgb || color_ok) && (!request->depth || depth_ok);
	if (all_ok)
	{
		RCLCPP_INFO(m_berxelLogger, "get_image response: SUCCESS (color=%d depth=%d)",
			color_ok ? 1 : 0, depth_ok ? 1 : 0);
	}
	else
	{
		RCLCPP_WARN(m_berxelLogger, "get_image response: PARTIAL/FAILED (color_ok=%d depth_ok=%d)",
			color_ok ? 1 : 0, depth_ok ? 1 : 0);
	}
}

void BerxelCameraDriver::berxelDepthFrameCallback(berxel::BerxelHawkFrame* pFrame)
{
	if (pFrame == NULL)
		return;

	trackStreamFrameValidity(berxel::BERXEL_HAWK_DEPTH_STREAM, pFrame);

	auto depth_image = std::make_shared<sensor_msgs::msg::Image>();
	depth_image->header.frame_id = m_depth_optical_frame_id;
	if (m_bEnableDeviceTimestamp) {
		depth_image->header.stamp = timesamp2rostime(pFrame->getTimeStamp());
	}
	else {
		depth_image->header.stamp = this->get_clock()->now();
	}
	depth_image->height = pFrame->getHeight();
	depth_image->width = pFrame->getWidth();
	depth_image->encoding = sensor_msgs::image_encodings::MONO16;

	depth_image->is_bigendian = false;
	depth_image->step = sizeof(unsigned char) * 2 * depth_image->width;
	depth_image->data.resize(pFrame->getDataSize());

	convertDepthToCv16UC((uint16_t*)pFrame->getData(), (uint16_t*)&depth_image->data[0], pFrame->getWidth(), pFrame->getHeight(), pFrame->getPixelType());
	uint16_t* pData = (uint16_t*)pFrame->getData();
	m_cameraInfo[BERXEL_HAWK_DEPTH_STREAM].width  = depth_image->width;
	m_cameraInfo[BERXEL_HAWK_DEPTH_STREAM].height = depth_image->height;
	m_cameraInfo[BERXEL_HAWK_DEPTH_STREAM].header.frame_id = m_depth_optical_frame_id;
	m_cameraInfo[BERXEL_HAWK_DEPTH_STREAM].header.stamp = depth_image->header.stamp;
	//m_imgDepthPublish.publish(depth_image, m_cameraInfo[BERXEL_HAWK_DEPTH_STREAM]);
	m_pDepthInfoPublish->publish(m_cameraInfo[BERXEL_HAWK_DEPTH_STREAM]);
	{
		std::lock_guard<std::mutex> lock(m_latestImagesMutex);
		m_latestDepthImage = depth_image;
	}
	m_latestImagesCv.notify_all();
	m_imgDepthPublish.publish(depth_image);

	const rclcpp::Time now = this->get_clock()->now();
	if (m_bDepthPublishTimeInitialized)
	{
		const double elapsed_ms = (now - m_lastDepthPublishTime).seconds() * 1000.0;
		if (elapsed_ms > kPublishIntervalWarnMs)
		{
			RCLCPP_WARN(m_berxelLogger, "Depth image publish interval too long: %.1f ms (> %.0f ms)",
				elapsed_ms, kPublishIntervalWarnMs);
		}
	}
	m_lastDepthPublishTime = now;
	m_bDepthPublishTimeInitialized = true;

	if (m_bEnablePointCloud)
	{
		sensor_msgs::msg::PointCloud2 msg_pointcloud;
		msg_pointcloud.header.stamp = depth_image->header.stamp;
		msg_pointcloud.header.frame_id = m_depth_optical_frame_id;
		msg_pointcloud.width = pFrame->getWidth();
		msg_pointcloud.height = pFrame->getHeight();
		msg_pointcloud.is_dense = true;

		sensor_msgs::PointCloud2Modifier modifier(msg_pointcloud);

		modifier.setPointCloud2Fields(3,
			"x", 1, sensor_msgs::msg::PointField::FLOAT32,
			"y", 1, sensor_msgs::msg::PointField::FLOAT32,
			"z", 1, sensor_msgs::msg::PointField::FLOAT32);
		modifier.setPointCloud2FieldsByString(1, "xyz");

		sensor_msgs::PointCloud2Iterator<float> iter_x(msg_pointcloud, "x");
		sensor_msgs::PointCloud2Iterator<float> iter_y(msg_pointcloud, "y");
		sensor_msgs::PointCloud2Iterator<float> iter_z(msg_pointcloud, "z");
		// if (m_pHawkDevice)
		// 	m_pHawkDevice->convertDepthToPointCloud(pFrame, 1000.0, m_pPointClouds);
		convertDepthToPointCloud(pFrame, m_pPointClouds);

		uint32_t valid_count = 0;
		int nSize = pFrame->getHeight() * pFrame->getWidth();
		for (int nIndex = 0; nIndex < nSize; nIndex++)
		{

			bool valid_pixel(m_pPointClouds[nIndex].z > 0);
			if (valid_pixel || m_bOrderedCloudPoint)
			{
				if (valid_pixel == 0) {
					*iter_x = *iter_y = *iter_z = 0xFFFFFFFF;
				} else {
					*iter_x = m_pPointClouds[nIndex].x;
					*iter_y = m_pPointClouds[nIndex].y;
					*iter_z = m_pPointClouds[nIndex].z;
				}

				valid_count++;
				++iter_x; ++iter_y; ++iter_z;
			}
		}

		if (!m_bOrderedCloudPoint)
		{
			msg_pointcloud.width = valid_count;
			msg_pointcloud.height = 1;
			msg_pointcloud.is_dense = true;
			modifier.resize(valid_count);
		}

		m_pCloudPointPublish->publish(msg_pointcloud);
	}
	if (m_alignedRgbd) {
		m_alignedRgbd->onDepth(depth_image);
	}
}

void BerxelCameraDriver::berxelIrFrameCallback(berxel::BerxelHawkFrame* pFrame)
{
	if (pFrame == NULL)
		return;

	auto ir_image = std::make_shared<sensor_msgs::msg::Image>();
	ir_image->header.frame_id = m_ir_optical_frame_id;
	// ir_image->header.stamp = this->get_clock()->now();
	if (m_bEnableDeviceTimestamp) {
		ir_image->header.stamp = timesamp2rostime(pFrame->getTimeStamp());
	}
	else {
		ir_image->header.stamp = this->get_clock()->now();
	}
	ir_image->height = pFrame->getHeight();
	ir_image->width = pFrame->getWidth();
	ir_image->encoding = "mono16";

	ir_image->is_bigendian = false;
	ir_image->step = sizeof(unsigned char) * 2 * ir_image->width;
	ir_image->data.resize(pFrame->getDataSize());

	memcpy(reinterpret_cast<char *>(&ir_image->data[0]), pFrame->getData(), pFrame->getDataSize());
	m_cameraInfo[BERXEL_HAWK_IR_STREAM].width  = ir_image->width;
	m_cameraInfo[BERXEL_HAWK_IR_STREAM].height = ir_image->height;
	m_cameraInfo[BERXEL_HAWK_IR_STREAM].header.frame_id = m_ir_optical_frame_id;
	m_cameraInfo[BERXEL_HAWK_IR_STREAM].header.stamp = ir_image->header.stamp;
	// m_imgIrPublish.publish(ir_image, m_cameraInfo[BERXEL_HAWK_IR_STREAM]);
	m_pIrInfoPublish->publish(m_cameraInfo[BERXEL_HAWK_IR_STREAM]);
	m_imgIrPublish.publish(ir_image);
}

void BerxelCameraDriver::convertDepthToCv16UC(uint16_t* pDepth, uint16_t* pCv16UC1,  int width, int height, berxel::BerxelHawkPixelType pixelType)
{
	if(pixelType == berxel::BERXEL_HAWK_PIXEL_TYPE_DEP_16BIT_13I_3D) {
		for(uint32_t i = 0; i < width * height; ++i)
			pCv16UC1[i] = pDepth[i] >> 3;
	} else {
		for(uint32_t i = 0; i < width * height; ++i)
			pCv16UC1[i] = pDepth[i] >> 4;
	}
}

void BerxelCameraDriver::berxelPublishTF()
{
    tf2::Quaternion q_c2co;
    geometry_msgs::msg::TransformStamped b2c_msg;
    geometry_msgs::msg::TransformStamped c2co_msg;
    tf2::Quaternion ir1_2_ir1o;
    geometry_msgs::msg::TransformStamped b2ir1_msg;
    geometry_msgs::msg::TransformStamped ir1_2_ir1o_msg;

    rclcpp::Time transform_ts_ = this->get_clock()->now();
    tf2::Quaternion q_camera;
    geometry_msgs::msg::TransformStamped camera_msg;
    camera_msg.header.stamp = transform_ts_;
    camera_msg.header.frame_id = m_base_frame_id;
    camera_msg.child_frame_id = m_camera_frame_id;
    camera_msg.transform.translation.x = m_camera_link_x;
    camera_msg.transform.translation.y = m_camera_link_y;
    camera_msg.transform.translation.z = m_camera_link_z;
    camera_msg.transform.rotation.x = 0;
    camera_msg.transform.rotation.y = 0;
    camera_msg.transform.rotation.z = 0;
    camera_msg.transform.rotation.w = 1;
    m_static_tf_broadcaster->sendTransform(camera_msg);

    tf2::Quaternion q_rgb;
    geometry_msgs::msg::TransformStamped rgb_msg;
    geometry_msgs::msg::TransformStamped rgb_optical_msg;

    rgb_msg.header.stamp = transform_ts_;
    rgb_msg.header.frame_id = m_camera_frame_id;
    rgb_msg.child_frame_id = m_color_frame_id;
    rgb_msg.transform.translation.x = m_camera_rgb_frame_x;
    rgb_msg.transform.translation.y = m_camera_rgb_frame_y;
    rgb_msg.transform.translation.z = m_camera_rgb_frame_z;
    rgb_msg.transform.rotation.x = 0;
    rgb_msg.transform.rotation.y = 0;
    rgb_msg.transform.rotation.z = 0;
    rgb_msg.transform.rotation.w = 1;
    m_static_tf_broadcaster->sendTransform(rgb_msg);

    q_rgb.setRPY(m_camera_rgb_optical_frame_roll * M_PI, m_camera_rgb_optical_frame_pitch * M_PI, m_camera_rgb_optical_frame_yaw * M_PI);
    rgb_optical_msg.header.stamp = transform_ts_;
    rgb_optical_msg.header.frame_id = m_color_frame_id;
    rgb_optical_msg.child_frame_id = m_color_optical_frame_id;
    rgb_optical_msg.transform.translation.x = 0;
    rgb_optical_msg.transform.translation.y = 0;
    rgb_optical_msg.transform.translation.z = 0;
    rgb_optical_msg.transform.rotation.x = q_rgb.getX();
    rgb_optical_msg.transform.rotation.y = q_rgb.getY();
    rgb_optical_msg.transform.rotation.z = q_rgb.getZ();
    rgb_optical_msg.transform.rotation.w = q_rgb.getW();
    m_static_tf_broadcaster->sendTransform(rgb_optical_msg);


	tf2::Quaternion q_depth;
	geometry_msgs::msg::TransformStamped depth_msg;
	geometry_msgs::msg::TransformStamped depth_optical_msg;

	depth_msg.header.stamp = transform_ts_;
    depth_msg.header.frame_id = m_camera_frame_id;
    depth_msg.child_frame_id = m_depth_frame_id;
    depth_msg.transform.translation.x = m_camera_depth_frame_x;
    depth_msg.transform.translation.y = m_camera_depth_frame_y;
    depth_msg.transform.translation.z = m_camera_depth_frame_z;
    depth_msg.transform.rotation.x = 0;
    depth_msg.transform.rotation.y = 0;
    depth_msg.transform.rotation.z = 0;
    depth_msg.transform.rotation.w = 1;
    m_static_tf_broadcaster->sendTransform(depth_msg);

    q_depth.setRPY(m_camera_depth_optical_frame_roll * M_PI, m_camera_depth_optical_frame_pitch * M_PI, m_camera_depth_optical_frame_yaw * M_PI);
    depth_optical_msg.header.stamp = transform_ts_;
    depth_optical_msg.header.frame_id = m_depth_frame_id;
    depth_optical_msg.child_frame_id = m_depth_optical_frame_id;
    depth_optical_msg.transform.translation.x = 0;
    depth_optical_msg.transform.translation.y = 0;
    depth_optical_msg.transform.translation.z = 0;
    depth_optical_msg.transform.rotation.x = q_depth.getX();
    depth_optical_msg.transform.rotation.y = q_depth.getY();
    depth_optical_msg.transform.rotation.z = q_depth.getZ();
    depth_optical_msg.transform.rotation.w = q_depth.getW();
    m_static_tf_broadcaster->sendTransform(depth_optical_msg);

	tf2::Quaternion q_ir;
	geometry_msgs::msg::TransformStamped ir_msg;
	geometry_msgs::msg::TransformStamped ir_optical_msg;

	ir_msg.header.stamp = transform_ts_;
    ir_msg.header.frame_id = m_camera_frame_id;
    ir_msg.child_frame_id = m_ir_frame_id;
    ir_msg.transform.translation.x = m_camera_depth_frame_x;
    ir_msg.transform.translation.y = m_camera_depth_frame_y;
    ir_msg.transform.translation.z = m_camera_depth_frame_z;
    ir_msg.transform.rotation.x = 0;
    ir_msg.transform.rotation.y = 0;
    ir_msg.transform.rotation.z = 0;
    ir_msg.transform.rotation.w = 1;
    m_static_tf_broadcaster->sendTransform(ir_msg);

    q_ir.setRPY(m_camera_depth_optical_frame_roll * M_PI, m_camera_depth_optical_frame_pitch * M_PI, m_camera_depth_optical_frame_yaw * M_PI);
    ir_optical_msg.header.stamp = transform_ts_;
    ir_optical_msg.header.frame_id = m_ir_frame_id;
    ir_optical_msg.child_frame_id = m_ir_optical_frame_id;
    ir_optical_msg.transform.translation.x = 0;
    ir_optical_msg.transform.translation.y = 0;
    ir_optical_msg.transform.translation.z = 0;
    ir_optical_msg.transform.rotation.x = q_ir.getX();
    ir_optical_msg.transform.rotation.y = q_ir.getY();
    ir_optical_msg.transform.rotation.z = q_ir.getZ();
    ir_optical_msg.transform.rotation.w = q_ir.getW();
    m_static_tf_broadcaster->sendTransform(ir_optical_msg);
}

void BerxelCameraDriver::initCameraIntrinsic()
{
	uint32_t nValue = 1;
	if (m_nColorWidth == 640 || m_nColorHeight == 640)
		nValue = 2;
	else if (m_nColorWidth == 320 || m_nColorHeight == 320)
		nValue = 4;
	else if (m_nColorWidth == 160 || m_nColorHeight == 100)
		nValue = 8;

	m_cameraIntrinsic[BERXEL_HAWK_COLOR_STREAM].fxParam = m_rgbIntrinsicParams.fxParam / nValue;
	m_cameraIntrinsic[BERXEL_HAWK_COLOR_STREAM].fyParam = m_rgbIntrinsicParams.fyParam / nValue;
	m_cameraIntrinsic[BERXEL_HAWK_COLOR_STREAM].cxParam = m_rgbIntrinsicParams.cxParam / nValue;
	m_cameraIntrinsic[BERXEL_HAWK_COLOR_STREAM].cyParam = m_rgbIntrinsicParams.cyParam / nValue;
	m_cameraIntrinsic[BERXEL_HAWK_COLOR_STREAM].k1Param = 0;//m_rgbIntrinsicParams.k1Param;
	m_cameraIntrinsic[BERXEL_HAWK_COLOR_STREAM].k2Param = 0;//m_rgbIntrinsicParams.k2Param;
	m_cameraIntrinsic[BERXEL_HAWK_COLOR_STREAM].p1Param = 0;//m_rgbIntrinsicParams.p1Param;
	m_cameraIntrinsic[BERXEL_HAWK_COLOR_STREAM].p2Param = 0;//m_rgbIntrinsicParams.p2Param;
	m_cameraIntrinsic[BERXEL_HAWK_COLOR_STREAM].k3Param = 0;//m_rgbIntrinsicParams.k3Param;

	nValue = 1;
	if (m_nDepthWidth == 640 || m_nDepthHeight == 640 || m_nDepthWidth == 568 || m_nDepthHeight == 350)
		nValue = 2;
	else if (m_nDepthWidth == 320 || m_nDepthHeight == 320 || m_nDepthWidth == 284 || m_nDepthHeight == 284)
		nValue = 4;
	else if (m_nDepthWidth == 160 || m_nDepthHeight == 100)
		nValue = 8;

	if (m_bEnableRegistration)
	{
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].fxParam = m_rgbIntrinsicParams.fxParam / nValue;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].fyParam = m_rgbIntrinsicParams.fyParam / nValue;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].cxParam = m_rgbIntrinsicParams.cxParam / nValue;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].cyParam = m_rgbIntrinsicParams.cyParam / nValue;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].k1Param = 0;//m_rgbIntrinsicParams.k1Param;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].k2Param = 0;//m_rgbIntrinsicParams.k2Param;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].p1Param = 0;//m_rgbIntrinsicParams.p1Param;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].p2Param = 0;//m_rgbIntrinsicParams.p2Param;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].k3Param = 0;//m_rgbIntrinsicParams.k3Param;
	}
	else
	{
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].fxParam = m_depthIntrinsicParams.fxParam / nValue;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].fyParam = m_depthIntrinsicParams.fyParam / nValue;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].cxParam = m_depthIntrinsicParams.cxParam / nValue;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].cyParam = m_depthIntrinsicParams.cyParam / nValue;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].k1Param = 0;//m_depthIntrinsicParams.k1Param;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].k2Param = 0;//m_depthIntrinsicParams.k2Param;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].p1Param = 0;//m_depthIntrinsicParams.p1Param;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].p2Param = 0;//m_depthIntrinsicParams.p2Param;
		m_cameraIntrinsic[BERXEL_HAWK_DEPTH_STREAM].k3Param = 0;//m_depthIntrinsicParams.k3Param;
	}

	if (m_nStreadmType == 0x20)
		nValue = 1;
	else
		nValue = 2;

	m_cameraIntrinsic[BERXEL_HAWK_IR_STREAM].fxParam = m_irIntrinsicParams.fxParam / nValue;
	m_cameraIntrinsic[BERXEL_HAWK_IR_STREAM].fyParam = m_irIntrinsicParams.fyParam / nValue;
	m_cameraIntrinsic[BERXEL_HAWK_IR_STREAM].cxParam = m_irIntrinsicParams.cxParam / nValue;
	m_cameraIntrinsic[BERXEL_HAWK_IR_STREAM].cyParam = m_irIntrinsicParams.cyParam / nValue;
	m_cameraIntrinsic[BERXEL_HAWK_IR_STREAM].k1Param = 0;//m_irIntrinsicParams.k1Param;
	m_cameraIntrinsic[BERXEL_HAWK_IR_STREAM].k2Param = 0;//m_irIntrinsicParams.k2Param;
	m_cameraIntrinsic[BERXEL_HAWK_IR_STREAM].p1Param = 0;//m_irIntrinsicParams.p1Param;
	m_cameraIntrinsic[BERXEL_HAWK_IR_STREAM].p2Param = 0;//m_irIntrinsicParams.p2Param;
	m_cameraIntrinsic[BERXEL_HAWK_IR_STREAM].k3Param = 0;//m_irIntrinsicParams.k3Param;
}

void BerxelCameraDriver::updateCameraInfo(berxel::BerxelHawkStreamType type)
{
	m_cameraInfo[type].distortion_model = "plumb_bob";
	m_cameraInfo[type].binning_x = m_cameraInfo[type].binning_y = 1;

	m_cameraInfo[type].d.resize(5);
	m_cameraInfo[type].d.at(0) = 0;//m_cameraIntrinsic[type].k1Param;
	m_cameraInfo[type].d.at(1) = 0;//m_cameraIntrinsic[type].k2Param;
	m_cameraInfo[type].d.at(2) = 0;//m_cameraIntrinsic[type].p1Param;
	m_cameraInfo[type].d.at(3) = 0;//m_cameraIntrinsic[type].p2Param;
	m_cameraInfo[type].d.at(4) = 0;//m_cameraIntrinsic[type].k3Param;

	m_cameraInfo[type].k.at(0) = m_cameraIntrinsic[type].fxParam;
	m_cameraInfo[type].k.at(2) = m_cameraIntrinsic[type].cxParam;
	m_cameraInfo[type].k.at(4) = m_cameraIntrinsic[type].fyParam;
	m_cameraInfo[type].k.at(5) = m_cameraIntrinsic[type].cyParam;
	m_cameraInfo[type].k.at(8) = 1;

	m_cameraInfo[type].p.at(0) = m_cameraInfo[type].k.at(0);
	m_cameraInfo[type].p.at(1) = 0;
	m_cameraInfo[type].p.at(2) = m_cameraInfo[type].k.at(2);
	m_cameraInfo[type].p.at(3) = 0;
	m_cameraInfo[type].p.at(4) = 0;
	m_cameraInfo[type].p.at(5) = m_cameraInfo[type].k.at(4);
	m_cameraInfo[type].p.at(6) = m_cameraInfo[type].k.at(5);
	m_cameraInfo[type].p.at(7) = 0;
	m_cameraInfo[type].p.at(8) = 0;
	m_cameraInfo[type].p.at(9) = 0;
	m_cameraInfo[type].p.at(10) = 1;
	m_cameraInfo[type].p.at(11) = 0;

	m_cameraInfo[type].r.at(0) = 1.0;
	m_cameraInfo[type].r.at(1) = 0.0;
	m_cameraInfo[type].r.at(2) = 0.0;
	m_cameraInfo[type].r.at(3) = 0.0;
	m_cameraInfo[type].r.at(4) = 1.0;
	m_cameraInfo[type].r.at(5) = 0.0;
	m_cameraInfo[type].r.at(6) = 0.0;
	m_cameraInfo[type].r.at(7) = 0.0;
	m_cameraInfo[type].r.at(8) = 1.0;

}

void* BerxelCameraDriver::berxelDataKeepLiveThread(void *obj)
{
	if (obj != NULL)
	{
		BerxelCameraDriver* pDriver = static_cast<BerxelCameraDriver*>(obj);
		if (pDriver != NULL)
		{
			pDriver->berxelDepthStreamMonitor();
		}
	}

	return NULL;
}

void BerxelCameraDriver::berxelDepthStreamMonitor()
{
	while (rclcpp::ok() && m_bThreadRunning)
	{
		if (m_bStreamRunning)
		{
#ifdef _WIN32
				Sleep(3000);
#else
				sleep(3);
#endif
			if (m_bHeartbeat == false)
			{
				RCLCPP_ERROR(m_berxelLogger, "Device %s No Data!!!", m_CurrentDeviceInfo.serialNumber);
				std::lock_guard<std::mutex> locker(m_mutex);
				m_pHawkDevice->stopStreams(m_nStreadmType);
				m_pContext->closeDevice(m_pHawkDevice);
				m_pHawkDevice = NULL;
				startCamera();
			}
			else
			{
				//RCLCPP_INFO(m_berxelLogger, "Device %s Data Normal!!!", m_CurrentDeviceInfo.serialNumber);
				m_bHeartbeat = false;
			}	
		}
		else
		{
#ifdef _WIN32
			Sleep(50);
#else
			usleep(50000);
#endif
			//RCLCPP_INFO(m_berxelLogger, "Device %s No Stream!!!", m_CurrentDeviceInfo.serialNumber);
		}

	}
}

}